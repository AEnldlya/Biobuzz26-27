package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The TeleOp Scrimage shooter for autonomous: same motors, directions, modes, voltage
 * feedforward + bang-bang controller, readiness check, and TeleOpShotRegression for RPM and
 * aimServo. Copied rather than shared so the working TeleOp is untouched; keep the two in sync.
 *
 * TeleOpShotRegression is only calibrated for the red AUDIENCE CELL. For the FAR CELL this uses
 * the same fit mirrored across the field center line (y -> 144 - y), since the two CELL ends of
 * the HIVE are mirror images. That mirror is an assumption until far shots are tested.
 */
public final class ScrimageShooter {
    // ---- Copied from TeleOpScrimage (keep in sync) ----
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_MAX_POWER = 1.0;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_RPM_TOLERANCE = 100.0;
    private static final double SHOOTER_MATCH_TOLERANCE = 100.0;
    private static final long SHOOTER_SETTLE_NS = 150_000_000L;
    private static final long SHOOTER_NO_FEEDBACK_NS = 800_000_000L;

    private final HardwareMap hardwareMap;
    private final DcMotorEx shooterMotor;
    private final DcMotorEx shooterMotor2;
    private final Servo aimServo;
    private final TeleOpShotRegression shotSettings = new TeleOpShotRegression();
    private final Controller controller1 = new Controller();
    private final Controller controller2 = new Controller();

    private boolean enabled = false;
    private double targetRpm = 0.0;
    private double rpm1 = 0.0, rpm2 = 0.0;
    private double power1 = 0.0, power2 = 0.0;
    private double batteryVolts = 12.0;
    private boolean voltageValid = false;
    private long voltageReadNs = 0;
    private long readySinceNs = 0;
    private long noFeedbackSinceNs = 0;
    private boolean ready = false;
    private String fault = null;
    private double lastAimPosition = Double.NaN;

    public ScrimageShooter(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "shooterMotor2");
        aimServo = hardwareMap.get(Servo.class, "aimServo");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setPower(0.0);
        shooterMotor2.setPower(0.0);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setAim(shotSettings.aimPosition());
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (enabled) fault = null;
    }

    /**
     * Shot settings from the robot pose and the (lead-adjusted) aim point for this CELL, then one
     * controller step. robot/goal null = hold the last settings, like TeleOp.
     */
    public void update(Pose robot, Pose goal, Field.CellSide cell) {
        long now = System.nanoTime();
        updateShotSettings(robot, goal, cell);

        double newTarget = enabled && fault == null ? shotSettings.rpm() : 0.0;
        if (newTarget == 0.0 || Math.abs(newTarget - targetRpm) > SHOOTER_RPM_TOLERANCE) {
            readySinceNs = 0;
            controller1.reset();
            controller2.reset();
        }
        targetRpm = newTarget;
        rpm1 = shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        rpm2 = shooterMotor2.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        if (targetRpm > 0.0) {
            if (!Double.isFinite(rpm1) || !Double.isFinite(rpm2)) {
                fault = "Invalid encoder reading";
            } else if (rpm1 < -100.0 || rpm2 < -100.0) {
                fault = "Encoder direction mismatch";
            } else if (targetRpm >= 100.0 && (rpm1 < 20.0 || rpm2 < 20.0)) {
                if (noFeedbackSinceNs == 0) noFeedbackSinceNs = now;
                if (now - noFeedbackSinceNs >= SHOOTER_NO_FEEDBACK_NS) {
                    fault = "Missing encoder feedback or stalled motor";
                }
            } else {
                noFeedbackSinceNs = 0;
            }
        } else {
            noFeedbackSinceNs = 0;
        }
        if (fault != null) targetRpm = 0.0;
        readVoltage(now);
        power1 = controller1.calculate(targetRpm, rpm1, batteryVolts);
        power2 = controller2.calculate(targetRpm, rpm2, batteryVolts);
        shooterMotor.setPower(power1);
        shooterMotor2.setPower(power2);
        boolean atSpeed = targetRpm > 0.0 && fault == null && rpm1 > 0.0 && rpm2 > 0.0
                && Math.abs(rpm1 - targetRpm) <= SHOOTER_RPM_TOLERANCE
                && Math.abs(rpm2 - targetRpm) <= SHOOTER_RPM_TOLERANCE
                && Math.abs(rpm1 - rpm2) <= SHOOTER_MATCH_TOLERANCE;
        if (!atSpeed) readySinceNs = 0;
        else if (readySinceNs == 0) readySinceNs = now;
        ready = atSpeed && now - readySinceNs >= SHOOTER_SETTLE_NS;
    }

    private void updateShotSettings(Pose robot, Pose goal, Field.CellSide cell) {
        if (robot == null || goal == null || cell == null) {
            shotSettings.updatePose(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false);
        } else if (cell == Field.CellSide.AUDIENCE) {
            shotSettings.updatePose(robot.x(), robot.y(), robot.heading(), goal.x(), goal.y(), true);
        } else {
            // FAR CELL: mirror across y = 72 so it looks like the calibrated AUDIENCE shot.
            shotSettings.updatePose(robot.x(), Field.SIZE - robot.y(), -robot.heading(),
                    goal.x(), Field.SIZE - goal.y(), true);
        }
        setAim(shotSettings.aimPosition());
    }

    private void setAim(double position) {
        if (!Double.isFinite(lastAimPosition) || Math.abs(position - lastAimPosition) >= 0.0001) {
            aimServo.setPosition(position);
            lastAimPosition = position;
        }
    }

    /** Up to speed AND the shot settings come from the live calibrated fit (not held/preset). */
    public boolean readyToShoot() {
        return ready && shotSettings.hasLiveGeometry();
    }

    public void stop() {
        enabled = false;
        targetRpm = 0.0;
        ready = false;
        readySinceNs = 0;
        controller1.reset();
        controller2.reset();
        power1 = power2 = 0.0;
        shooterMotor.setPower(0.0);
        shooterMotor2.setPower(0.0);
    }

    /** Standing-shot check used by INIT validation: is this pose inside the calibrated fit? */
    public static String calibrationProblem(Pose robot, Field.CellSide cell) {
        TeleOpShotRegression fit = new TeleOpShotRegression();
        Pose goal = Field.cellAimPoint(Alliance.RED, cell);
        if (cell == Field.CellSide.AUDIENCE) {
            fit.updatePose(robot.x(), robot.y(), robot.heading(), goal.x(), goal.y(), true);
        } else {
            fit.updatePose(robot.x(), Field.SIZE - robot.y(), -robot.heading(),
                    goal.x(), Field.SIZE - goal.y(), true);
        }
        if (!fit.hasLiveGeometry()) return fit.status();
        if (fit.isExtrapolated()) {
            return String.format(java.util.Locale.US, "%.0f in from the CELL; calibrated %.0f-%.0f in",
                    fit.distanceIn(), TeleOpShotRegression.MIN_DISTANCE_IN, TeleOpShotRegression.MAX_DISTANCE_IN);
        }
        return null;
    }

    private void readVoltage(long now) {
        if (voltageReadNs != 0 && now - voltageReadNs < 250_000_000L) return;
        voltageReadNs = now;
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double volts = sensor.getVoltage();
            if (Double.isFinite(volts) && volts > 8.0 && volts < 16.0) lowest = Math.min(lowest, volts);
        }
        voltageValid = Double.isFinite(lowest);
        batteryVolts = voltageValid ? lowest : 12.0;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shot settings", shotSettings.status());
        telemetry.addData("Shot distance / RPM / aim", "%.1f in / %.0f / %.3f",
                shotSettings.distanceIn(), targetRpm, lastAimPosition);
        telemetry.addData("Shooter RPM 1 / 2", "%.0f / %.0f%s", rpm1, rpm2, ready ? "  READY" : "");
        if (fault != null) telemetry.addData("Shooter FAULT", fault);
    }

    /** Copied from TeleOpScrimage.ShooterHybridController (keep in sync). */
    private static final class Controller {
        private static final double KV_VOLTS_PER_RPM = 12.0 / SHOOTER_MAX_RPM;
        private static final double FEEDFORWARD_SCALE = 0.95;
        private static final double BOOST_START_ERROR_RPM = 100.0;
        private static final double COAST_OVERSPEED_RPM = 100.0;
        private boolean boosting = false;

        double calculate(double targetRpm, double measuredRpm, double batteryVolts) {
            if (!Double.isFinite(targetRpm) || !Double.isFinite(measuredRpm)
                    || !Double.isFinite(batteryVolts) || targetRpm <= 0.0 || batteryVolts <= 0.0) {
                reset();
                return 0.0;
            }
            double error = targetRpm - measuredRpm;
            if (error > BOOST_START_ERROR_RPM) boosting = true;
            else if (error <= 0.0) boosting = false;
            if (measuredRpm > targetRpm + COAST_OVERSPEED_RPM) return 0.0;
            double feedforward = FEEDFORWARD_SCALE * KV_VOLTS_PER_RPM * targetRpm / batteryVolts;
            double output = feedforward
                    + (boosting ? Math.max(0.0, SHOOTER_MAX_POWER - feedforward) : 0.0);
            return Math.max(0.0, Math.min(SHOOTER_MAX_POWER, output));
        }

        void reset() { boosting = false; }
    }
}
