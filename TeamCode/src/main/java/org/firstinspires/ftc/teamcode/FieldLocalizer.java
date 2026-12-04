package org.firstinspires.ftc.teamcode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.LongSupplier;
import java.util.function.Supplier;

/**
 * One field pose for the drivetrain and turret. Pinpoint fuses its internal IMU with both
 * odometry pods; Pedro exposes field X/Y velocity in inches/second and CCW yaw in radians/second.
 * This wrapper rejects unhealthy samples and makes a pose reset also reset the motion state.
 */
public final class FieldLocalizer implements Localizer {
    private static final long MAX_SAMPLE_AGE_NS = 250_000_000L;

    private final Localizer source;
    private final Supplier<GoBildaPinpointDriver.DeviceStatus> deviceStatus;
    private final LongSupplier nanoTime;
    /**
     * Real strafe distance / strafe distance the Pinpoint reports. The Pinpoint has one tick
     * resolution for both pods, so a strafe-only error is corrected here in software.
     */
    private final double strafeScale;
    /** Strafe pod's forward offset (Pinpoint yPodOffset), in the pose's distance unit. */
    private final double strafePodForwardOffset;
    private MotionState motion = MotionState.zero();
    /** Last uncorrected Pinpoint pose; null until the first sample after a pose write. */
    private Pose lastRawPose;
    private Pose pendingPose;
    private boolean ready;
    private long lastGoodSampleNs;
    private String status = "Waiting for Pinpoint";

    public FieldLocalizer(HardwareMap hardwareMap, PinpointConfig config, double strafeScale) {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        source = new PinpointLocalizer(hardwareMap, config);
        deviceStatus = pinpoint::getDeviceStatus;
        nanoTime = System::nanoTime;
        this.strafeScale = requirePositive(strafeScale);
        strafePodForwardOffset = config.globalDistanceUnit.get()
                .fromUnit(config.offsetUnits.get(), config.yPodOffset.get());
        status = deviceStatus.get().toString();
    }

    /** Package-private dependency seam for deterministic sensor/reset tests. */
    FieldLocalizer(Localizer source, Supplier<GoBildaPinpointDriver.DeviceStatus> deviceStatus,
                   LongSupplier nanoTime) {
        this(source, deviceStatus, nanoTime, 1.0, 0.0);
    }

    FieldLocalizer(Localizer source, Supplier<GoBildaPinpointDriver.DeviceStatus> deviceStatus,
                   LongSupplier nanoTime, double strafeScale, double strafePodForwardOffset) {
        this.source = source;
        this.deviceStatus = deviceStatus;
        this.nanoTime = nanoTime;
        this.strafeScale = requirePositive(strafeScale);
        this.strafePodForwardOffset = strafePodForwardOffset;
    }

    private static double requirePositive(double scale) {
        if (!Double.isFinite(scale) || scale <= 0.0) {
            throw new IllegalArgumentException("Strafe scale must be a positive finite number");
        }
        return scale;
    }

    /**
     * Re-anchor X, Y and IMU heading to a known field pose. This does not zero the turret encoder
     * or recalibrate the IMU. Calibration at INIT must finish before sending a pending anchor.
     * A fresh sensor sample is required before automatic aiming is ready again.
     */
    @Override
    public void setPose(Pose pose) {
        if (!isFinite(pose)) {
            throw new IllegalArgumentException("Field pose must contain finite X, Y and heading");
        }
        pendingPose = pose;
        motion = MotionState.ofVelocity(pose, Velocity.zero());
        lastRawPose = null;
        ready = false;
        lastGoodSampleNs = 0;
        status = "Pose reset: waiting for a fresh sample";
        if (deviceStatus.get() == GoBildaPinpointDriver.DeviceStatus.READY) {
            applyPendingPose();
        }
    }

    @Override
    public void update() {
        try {
            source.update();
            GoBildaPinpointDriver.DeviceStatus currentStatus = deviceStatus.get();
            if (currentStatus != GoBildaPinpointDriver.DeviceStatus.READY) {
                reject(currentStatus.toString());
                return;
            }
            if (pendingPose != null) {
                applyPendingPose();
                // This read predates the position write; never publish its old velocity/heading.
                return;
            }
            MotionState sample = source.state();
            if (sample == null || !isFinite(sample.pose()) || !isFinite(sample.velocity())) {
                reject("Invalid Pinpoint pose/velocity");
                return;
            }
            motion = correctStrafe(sample);
            lastGoodSampleNs = nanoTime.getAsLong();
            ready = true;
            status = "READY";
        } catch (RuntimeException failure) {
            reject("Pinpoint read/write error: " + failure.getClass().getSimpleName());
        }
    }

    private void applyPendingPose() {
        try {
            source.setPose(pendingPose);
            pendingPose = null;
            lastRawPose = null;
            ready = false;
            status = "Pose reset: waiting for a fresh sample";
        } catch (RuntimeException failure) {
            // Retain the requested anchor so a recovered device receives it before aiming resumes.
            reject("Pinpoint pose write error: " + failure.getClass().getSimpleName());
        }
    }

    /**
     * Scales the robot-relative sideways part of each Pinpoint pose step and velocity by
     * strafeScale; forward motion and heading pass through unchanged. The Pinpoint removes
     * offset * turn from the strafe pod before reporting, so that turn part is put back, the
     * pod reading is scaled, and the turn part is removed again. Turning in place stays put.
     */
    private MotionState correctStrafe(MotionState sample) {
        Pose raw = sample.pose();
        Velocity v = sample.velocity();
        double turnCorrection = (strafeScale - 1.0) * strafePodForwardOffset;

        double cos = Math.cos(raw.heading());
        double sin = Math.sin(raw.heading());
        double forwardVel = v.vx * cos + v.vy * sin;
        double strafeVel = (-v.vx * sin + v.vy * cos) * strafeScale + turnCorrection * v.omega;
        Velocity velocity = new Velocity(forwardVel * cos - strafeVel * sin,
                forwardVel * sin + strafeVel * cos, v.omega);

        Pose pose;
        if (lastRawPose == null) {
            pose = raw;
        } else {
            double turn = wrapAngle(raw.heading() - lastRawPose.heading());
            double midHeading = lastRawPose.heading() + turn / 2.0;
            double c = Math.cos(midHeading);
            double s = Math.sin(midHeading);
            double dx = raw.x() - lastRawPose.x();
            double dy = raw.y() - lastRawPose.y();
            double forward = dx * c + dy * s;
            double strafe = (-dx * s + dy * c) * strafeScale + turnCorrection * turn;
            Pose previous = motion.pose();
            pose = new Pose(previous.x() + forward * c - strafe * s,
                    previous.y() + forward * s + strafe * c, raw.heading());
        }
        lastRawPose = raw;
        return MotionState.ofVelocity(pose, velocity);
    }

    private static double wrapAngle(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private void reject(String reason) {
        motion = MotionState.ofVelocity(motion.pose(), Velocity.zero());
        ready = false;
        status = reason;
    }

    @Override
    public MotionState state() {
        return motion;
    }

    /** Recalibrate only while stationary. Driver position resets should use setPose instead. */
    @Override
    public void reset() {
        pendingPose = motion.pose();
        reject("Calibrating Pinpoint: keep robot stationary");
        source.reset();
    }

    public boolean isReady() {
        return ready && nanoTime.getAsLong() - lastGoodSampleNs <= MAX_SAMPLE_AGE_NS;
    }

    public String status() {
        return ready && !isReady() ? "Stale Pinpoint sample" : status;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Localization", status());
        Velocity velocity = motion.velocity();
        telemetry.addData("Field velocity", "x %.1f  y %.1f in/s  turn %.1f deg/s",
                velocity.vx, velocity.vy, Math.toDegrees(velocity.omega));
    }

    public static boolean isFinite(Pose pose) {
        return pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    private static boolean isFinite(Velocity velocity) {
        return velocity != null && Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy)
                && Double.isFinite(velocity.omega);
    }
}
