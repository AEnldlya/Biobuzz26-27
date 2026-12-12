package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Synchronized Axon MK2 position servos moving together; no external turret-angle feedback. */
public final class ServoTurret {
    private final ServoImplEx servo1;
    private final ServoImplEx servo2;
    private final ServoTurretAim aim = new ServoTurretAim();
    private boolean enabled = true;
    private long lastNs;
    private double lastPosition = Double.NaN;
    private double lastPosition2 = Double.NaN;
    private boolean configured;
    private int lastResetCount;
    // There is no turret feedback, so estimate where it physically is: it follows the command at
    // no more than this speed; isOnTarget() waits for this estimate to catch up with the
    // 400 deg/s command and then settle. Lower this estimate if shots still go early.
    public static double PHYSICAL_RATE_DEG_PER_SEC = 300.0;
    private double estimatedDeg = 0.0; // the constructor centers the turret (0 deg)

    public ServoTurret(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /** false makes no configuration/position writes until tracking has a valid reset pose. */
    public ServoTurret(HardwareMap hardwareMap, boolean centerOnInit) {
        this(hardwareMap.get(ServoImplEx.class, "turretServo"),
                hardwareMap.get(ServoImplEx.class, "turretServo2"), centerOnInit);
    }

    /** Also allows controller-level checks without a robot or an Android HardwareMap. */
    ServoTurret(ServoImplEx servo1, ServoImplEx servo2, boolean centerOnInit) {
        if (servo1.getController() == servo2.getController()
                && servo1.getPortNumber() == servo2.getPortNumber()) {
            throw new IllegalArgumentException(
                    "turretServo and turretServo2 must use different physical servo ports");
        }
        this.servo1 = servo1;
        this.servo2 = servo2;
        if (centerOnInit) {
            writePair(ServoTurretAim.NEUTRAL, aim.servo2Position());
        }
        lastNs = System.nanoTime();
    }

    private void writePair(double position1, double position2) {
        ensureConfigured();
        // Never gate the pair on servo 1 alone: servo 2 needs its own position and enabled PWM
        // even when servo 1 is holding still. Load both positions before enabling the outputs.
        servo1.setPosition(position1);
        servo2.setPosition(position2);
        servo1.setPwmEnable();
        servo2.setPwmEnable();
        lastPosition = position1;
        lastPosition2 = position2;
    }

    private void ensureConfigured() {
        if (configured) return;
        configure(servo1);
        configure(servo2);
        configured = true;
    }

    /** Mandatory auto handoff: exactly 0.5 on BOTH servos, bypassing trim and slew. */
    public void center() {
        enabled = false;
        aim.center();
        writePair(0.5, 0.5);
        estimatedDeg = 0;
        onTargetSinceNs = 0;
        lastNs = System.nanoTime();
    }

    private static void configure(ServoImplEx servo) {
        // Axon MK2 specifies 500-2500 us for full 360-degree travel.
        // User correction: both servos increase clockwise and use identical position commands.
        servo.setDirection(Servo.Direction.FORWARD);
        servo.scaleRange(0.0, 1.0);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    // ---- Shooting while moving (TeleOp, via update(RedGoalDistance, ...)) ----
    /**
     * OFF for now (2026-12-12, by request): TeleOp aims straight at the goal and RPM/hood use the
     * actual distance, exactly as before. Set true to lead the goal while driving.
     */
    public static boolean SHOOT_WHILE_MOVING = false;
    /**
     * Seconds from the ball leaving the shooter until it drops into the CELL. The ball keeps the
     * robot's velocity, so the turret aims velocity x this time ahead of the goal and the shot
     * RPM/hood use that aimed distance. ~1.0 s was measured at 48 in on 2026-11-17 (before the
     * current shot fit). Tune live with Gamepad 2 D-pad up/down: drive steadily sideways past the
     * goal while it fires. Misses AHEAD in the direction you drive -> increase. Misses BEHIND ->
     * decrease. Changes last until the Robot Controller app restarts; copy the final value here.
     */
    public static double FLIGHT_TIME_S = 1.0;
    public static final double MIN_FLIGHT_TIME_S = 0.2;
    public static final double MAX_FLIGHT_TIME_S = 2.5;
    /** 1 = full lead; 0 = aim straight at the goal (turns moving-shot compensation off). */
    public static double LEAD_GAIN = 1.0;
    /**
     * Aim for where the robot will be this far ahead, so the Axon servos lagging behind their
     * command don't leave the turret pointing behind while the robot turns or strafes. A starting
     * estimate, NOT measured: raise it if shots trail while spinning, lower it if they lead.
     */
    public static double AIM_LATENCY_S = 0.08;
    /** Smooths Pinpoint velocity so the lead (and shot RPM) does not chase sensor noise. */
    public static double VELOCITY_FILTER_S = 0.05;
    /** Below these the robot counts as standing still: no lead, so noise can't wiggle the aim. */
    public static double STILL_SPEED_IN_PER_S = 1.5;
    public static double STILL_TURN_DEG_PER_S = 4.0;

    private double vx, vy, omega; // smoothed field velocity: in/s, in/s, rad/s CCW
    private boolean velocityValid;

    public static void adjustFlightTime(double changeS) {
        if (Double.isFinite(changeS)) FLIGHT_TIME_S = flightTimeS() + changeS;
        FLIGHT_TIME_S = flightTimeS();
    }

    /** FLIGHT_TIME_S kept inside what the aim math accepts. */
    public static double flightTimeS() {
        return Double.isFinite(FLIGHT_TIME_S)
                ? Math.max(MIN_FLIGHT_TIME_S, Math.min(MAX_FLIGHT_TIME_S, FLIGHT_TIME_S)) : 1.0;
    }

    /**
     * Call only during active loops, after the shared field tracker updates. Leads moving shots
     * only when SHOOT_WHILE_MOVING is on; otherwise the standing aim (lead distance stays 0).
     */
    public void update(RedGoalDistance tracking, boolean togglePressed) {
        if (lastResetCount != tracking.resetCount()) {
            aim.resetTracking();
            releaseOutputs();
            velocityValid = false;
            lastResetCount = tracking.resetCount();
        }
        if (SHOOT_WHILE_MOVING) {
            update(tracking.poseIfReady(), tracking.velocityIfReady(),
                    tracking.closestRedCellIfReady(), togglePressed);
        } else {
            velocityValid = false;
            update(tracking.poseIfReady(), tracking.closestRedCellIfReady(), togglePressed);
        }
    }

    /**
     * Standing aim for any FIELD pose source (e.g. the auto's follower converted to the field).
     * Aims straight at goal; null pose/goal holds the last command.
     */
    public void update(Pose robot, Pose goal, boolean togglePressed) {
        track(robot, null, goal, togglePressed, false);
    }

    /** Moving aim: as above, plus FIELD velocity for the lead. Null velocity holds the command. */
    public void update(Pose robot, Velocity fieldVelocity, Pose goal, boolean togglePressed) {
        track(robot, fieldVelocity, goal, togglePressed, true);
    }

    private void track(Pose robot, Velocity velocity, Pose goal, boolean togglePressed,
                       boolean lead) {
        if (togglePressed) {
            enabled = !enabled;
            if (!enabled) releaseOutputs();
        }
        long now = System.nanoTime();
        double dt = (now - lastNs) / 1e9;
        lastNs = now;
        boolean valid = robot != null && goal != null && (!lead || velocity != null);
        double x = valid ? robot.x() : Double.NaN;
        double y = valid ? robot.y() : Double.NaN;
        double heading = valid ? robot.heading() : Double.NaN;
        double goalX = valid ? goal.x() : Double.NaN;
        double goalY = valid ? goal.y() : Double.NaN;
        boolean write;
        if (lead) {
            smoothVelocity(valid ? velocity : null, dt);
            // Bad velocity data invalidates the whole moving solution: hold the last command.
            if (!velocityValid) x = Double.NaN;
            boolean moving = velocityValid && speedInPerS() >= STILL_SPEED_IN_PER_S;
            boolean turning = velocityValid && Math.abs(turnDegPerS()) >= STILL_TURN_DEG_PER_S;
            double flight = flightTimeS();
            write = aim.updateMoving(enabled, x, y, heading,
                    moving ? vx : 0, moving ? vy : 0, turning ? omega : 0, goalX, goalY,
                    clamp(AIM_LATENCY_S, 0, 0.5), clamp(LEAD_GAIN, 0, 2), d -> flight, dt);
        } else {
            write = aim.update(enabled, x, y, heading, goalX, goalY, dt);
        }
        if (write) writePair(aim.servo1Position(), aim.servo2Position());
        followCommand(dt);
        trackOnTarget(write, now);
    }

    private void smoothVelocity(Velocity sample, double dt) {
        if (sample == null || !Double.isFinite(sample.vx) || !Double.isFinite(sample.vy)
                || !Double.isFinite(sample.omega)) {
            velocityValid = false;
            return;
        }
        double alpha = !velocityValid || !(dt > 0) || !(VELOCITY_FILTER_S > 0)
                ? 1.0 : Math.min(1.0, dt / (VELOCITY_FILTER_S + dt));
        vx += alpha * (sample.vx - vx);
        vy += alpha * (sample.vy - vy);
        omega += alpha * (sample.omega - omega);
        velocityValid = true;
    }

    /** Smoothed robot speed, in/s (NaN before the first valid moving update). */
    public double speedInPerS() { return velocityValid ? Math.hypot(vx, vy) : Double.NaN; }

    /** Smoothed robot turn rate, deg/s counterclockwise (NaN before valid data). */
    public double turnDegPerS() { return velocityValid ? Math.toDegrees(omega) : Double.NaN; }

    /** Add to the actual goal distance for the moving-shot RPM/hood distance (0 standing still). */
    public double leadDistanceIn() { return aim.leadDistanceIn(); }

    public ServoTurretAim.Status status() { return aim.status(); }

    private static double clamp(double value, double low, double high) {
        return Double.isFinite(value) ? Math.max(low, Math.min(high, value)) : low;
    }

    // Autonomous: Axon servos have no feedback, so "on target" = the command has been on the aim
    // continuously for SETTLE_SECONDS, giving the servos time to physically arrive.
    public static double ON_TARGET_DEG = 2.0;
    public static double SETTLE_SECONDS = 0.25;
    private long onTargetSinceNs;

    /**
     * Autonomous aim at a chosen CELL from the follower's pose and field velocity, with lead for
     * shooting while moving. robot/velocity null = hold the last command (invalid localization).
     */
    public void updateAuto(Pose robot, Velocity velocity, Pose goal, double flightTimeS) {
        long now = System.nanoTime();
        double dt = (now - lastNs) / 1e9;
        lastNs = now;
        boolean valid = robot != null && velocity != null && goal != null;
        boolean write = aim.updateMoving(enabled,
                valid ? robot.x() : Double.NaN, valid ? robot.y() : Double.NaN,
                valid ? robot.heading() : Double.NaN,
                valid ? velocity.vx : Double.NaN, valid ? velocity.vy : Double.NaN,
                valid ? velocity.omega : Double.NaN,
                valid ? goal.x() : Double.NaN, valid ? goal.y() : Double.NaN, flightTimeS, dt);
        if (write) writePair(aim.servo1Position(), aim.servo2Position());
        followCommand(dt);
        trackOnTarget(write, now);
    }

    /** Move the physical-position estimate toward the command at PHYSICAL_RATE_DEG_PER_SEC. */
    private void followCommand(double dt) {
        if (!Double.isFinite(dt) || dt <= 0) return;
        double maxStep = PHYSICAL_RATE_DEG_PER_SEC * dt;
        estimatedDeg += Math.max(-maxStep, Math.min(maxStep, aim.commandDeg() - estimatedDeg));
    }

    private void trackOnTarget(boolean write, long now) {
        boolean arrived = Math.abs(aim.commandDeg() - estimatedDeg) <= ON_TARGET_DEG;
        if (write && arrived && aim.commandOnTarget(ON_TARGET_DEG)) {
            if (onTargetSinceNs == 0) onTargetSinceNs = now;
        } else {
            onTargetSinceNs = 0;
        }
    }

    /** Remove PWM rather than holding a position signal when the driver stops the turret. */
    public void stop() {
        enabled = false;
        releaseOutputs();
    }

    private void releaseOutputs() {
        onTargetSinceNs = 0;
        if (!configured) return;
        servo1.setPwmDisable();
        servo2.setPwmDisable();
    }

    /** Command and estimated physical angle are both settled at the current target. */
    public boolean isOnTarget() {
        return onTargetSinceNs != 0 && (System.nanoTime() - onTargetSinceNs) / 1e9 >= SETTLE_SECONDS;
    }

    /** Make isOnTarget() wait a fresh SETTLE_SECONDS, e.g. once the robot finishes a turn. */
    public void restartSettle() {
        onTargetSinceNs = 0;
    }

    /** Goal direction from the last update, degrees clockwise from the robot's front (NaN if none). */
    public double bearingDeg() { return aim.bearingDeg(); }

    /** Commanded turret angle, degrees clockwise from the robot's front. */
    public double commandDeg() { return aim.commandDeg(); }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret servo 1 connection", servo1.getConnectionInfo());
        telemetry.addData("Turret servo 2 connection", servo2.getConnectionInfo());
        if (!Double.isFinite(lastPosition)) {
            telemetry.addLine("Turret waiting for position reset: no servo position command sent.");
            return;
        }
        telemetry.addData("Turret auto aim", aim.status());
        telemetry.addData("Turret bearing / reachable / command", "%.1f / %.1f / %.1f deg CW",
                aim.bearingDeg(), aim.reachableDeg(), aim.commandDeg());
        telemetry.addData("Turret servo commands 1 / 2", "%.4f / %.4f",
                lastPosition, lastPosition2);
        telemetry.addData("Turret estimated angle / on target", "%.1f deg CW / %s",
                estimatedDeg, isOnTarget() ? "YES" : "no");
        telemetry.addLine("Gamepad 2 Share: disable/resume BOTH turret outputs. No measured angle feedback.");
        if (aim.status() == ServoTurretAim.Status.TRAVEL_LIMIT) {
            telemetry.addLine("Goal outside turret travel: turn the robot to bring it within range.");
        }
    }
}
