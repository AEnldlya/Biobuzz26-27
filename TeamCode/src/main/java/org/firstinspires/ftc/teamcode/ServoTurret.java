package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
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
    private double lastPosition = ServoTurretAim.NEUTRAL;
    // There is no turret feedback, so estimate where it physically is: it follows the command at
    // no more than this speed. Kept below the 400 deg/s command limit on purpose, so isOnTarget()
    // waits for a real (loaded, slower) servo to arrive. Lower it if shots still go early.
    public static double PHYSICAL_RATE_DEG_PER_SEC = 300.0;
    private double estimatedDeg = 0.0; // the constructor centers the turret (0 deg)

    public ServoTurret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(ServoImplEx.class, "turretServo");
        servo2 = hardwareMap.get(ServoImplEx.class, "turretServo2");
        configure(servo1);
        configure(servo2);
        // User calibration: both at 0.5 point the shooter along the robot's front.
        servo1.setPosition(ServoTurretAim.NEUTRAL);
        servo2.setPosition(aim.servo2Position()); // neutral plus SERVO2_TRIM
        lastNs = System.nanoTime();
    }

    private static void configure(ServoImplEx servo) {
        // Axon MK2 specifies 500-2500 us for full 360-degree travel.
        // User correction: both servos increase clockwise and use identical position commands.
        servo.setDirection(Servo.Direction.FORWARD);
        servo.scaleRange(0.0, 1.0);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    /** Call only during active loops, after the shared field tracker updates. */
    public void update(RedGoalDistance tracking, boolean togglePressed) {
        update(tracking.poseIfReady(), tracking.closestRedCellIfReady(), togglePressed);
    }

    /**
     * The TeleOp tracking itself, for any FIELD pose source (TeleOp's RedGoalDistance, or the
     * auto's follower converted to the field). Aims at goal; null pose/goal holds the last command.
     */
    public void update(Pose robot, Pose goal, boolean togglePressed) {
        if (togglePressed) enabled = !enabled;
        long now = System.nanoTime();
        double dt = (now - lastNs) / 1e9;
        lastNs = now;
        boolean valid = robot != null && goal != null;
        boolean write = aim.update(enabled,
                valid ? robot.x() : Double.NaN, valid ? robot.y() : Double.NaN,
                valid ? robot.heading() : Double.NaN,
                valid ? goal.x() : Double.NaN, valid ? goal.y() : Double.NaN, dt);
        if (write && Math.abs(aim.servo1Position() - lastPosition) > 0.0001) {
            servo1.setPosition(aim.servo1Position());
            servo2.setPosition(aim.servo2Position());
            lastPosition = aim.servo1Position();
        }
        followCommand(dt);
        trackOnTarget(write, now);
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
    public void updateAuto(Pose robot, com.pedropathing.math.Velocity velocity, Pose goal,
                           double flightTimeS) {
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
        if (write && Math.abs(aim.servo1Position() - lastPosition) > 0.0001) {
            servo1.setPosition(aim.servo1Position());
            servo2.setPosition(aim.servo2Position());
            lastPosition = aim.servo1Position();
        }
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

    /**
     * Command on the aim AND the estimated physical turret there, continuously for SETTLE_SECONDS.
     * Works after either update() or updateAuto().
     */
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
        telemetry.addData("Turret auto aim", aim.status());
        telemetry.addData("Turret bearing / reachable / command", "%.1f / %.1f / %.1f deg CW",
                aim.bearingDeg(), aim.reachableDeg(), aim.commandDeg());
        telemetry.addData("Turret servo commands 1 / 2", "%.4f / %.4f",
                aim.servo1Position(), aim.servo2Position());
        telemetry.addData("Turret estimated angle / on target", "%.1f deg CW / %s",
                estimatedDeg, isOnTarget() ? "YES" : "no");
        telemetry.addLine("Gamepad 2 Share: pause/resume turret aim. Commanded angle is not measured feedback.");
        if (aim.status() == ServoTurretAim.Status.TRAVEL_LIMIT) {
            telemetry.addLine("Goal outside turret travel: turn the robot to bring it within range.");
        }
    }
}
