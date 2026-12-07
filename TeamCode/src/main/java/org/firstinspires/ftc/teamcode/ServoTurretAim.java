package org.firstinspires.ftc.teamcode;

/** Hardware-independent aiming and paired-servo mapping. Angles are clockwise from robot front. */
public final class ServoTurretAim {
    public static final double NEUTRAL = 0.5;
    public static final double SERVO_RANGE_DEG = 360.0; // Axon MAX/MINI MK2 in full-range position mode
    public static final double TURRET_TURNS_PER_SERVO_TURN = 0.868965537;
    public static final double TURRET_RANGE_DEG = SERVO_RANGE_DEG * TURRET_TURNS_PER_SERVO_TURN;
    public static final double MAX_ANGLE_DEG = TURRET_RANGE_DEG / 2.0;
    // Fastest the turret command may move. Raised from 240 so the turret keeps up when the robot
    // spins. The Axons can do roughly 450-500 deg/s at the turret; a sudden full-speed jump has
    // browned out servo power before (see the dropdown), so stay below that. Lower this if the
    // turret or other servos twitch/reset during fast turns.
    public static double MAX_COMMAND_RATE_DEG_PER_SEC = 400.0;
    // Hold the same travel limit through the unreachable rear sector to avoid wrap chatter.
    private static final double WRAP_HYSTERESIS_DEG = 180.0 - MAX_ANGLE_DEG + 5.0;
    // Turret turning axis relative to the center of the 18 x 14 in footprint (the point the
    // Pinpoint offsets and resets use). Measured 2026-12-06: 10 in from the front edge = 1 in
    // behind center, on the centerline. Was -1.5.
    public static final double PIVOT_FORWARD_IN = -1.0;
    public static final double PIVOT_LEFT_IN = 0.0;

    public enum Status { WAITING_FOR_START, TRACKING, TRAVEL_LIMIT, INVALID_POSE, PAUSED }
    private double commandDeg;
    private double bearingDeg = Double.NaN;
    private double reachableDeg = Double.NaN;
    private Status status = Status.WAITING_FOR_START;

    /** Returns false when no new servo command should be issued. Holds last command on bad data. */
    public boolean update(boolean enabled, double x, double y, double headingRad,
                          double goalX, double goalY, double dtSeconds) {
        bearingDeg = reachableDeg = Double.NaN;
        if (!enabled) {
            status = Status.PAUSED;
            return false;
        }
        TurretAim.Solution aim = TurretAim.solve(x, y, headingRad, 0, 0, 0,
                goalX, goalY, PIVOT_FORWARD_IN, PIVOT_LEFT_IN, 0, 0, null);
        if (!aim.valid || !Double.isFinite(dtSeconds) || dtSeconds <= 0) {
            status = Status.INVALID_POSE;
            return false;
        }
        bearingDeg = aim.geometricAngleDeg;
        reachableDeg = TurretAim.reachableAngle(bearingDeg, commandDeg,
                -MAX_ANGLE_DEG, MAX_ANGLE_DEG, WRAP_HYSTERESIS_DEG);
        boolean limited = Math.abs(TurretAim.wrapDeg(reachableDeg - bearingDeg)) > 0.01;
        status = limited ? Status.TRAVEL_LIMIT : Status.TRACKING;
        // Cap the time step as well as the speed so a delayed loop cannot cause a large jump.
        double maxStep = MAX_COMMAND_RATE_DEG_PER_SEC * Math.min(dtSeconds, 0.05);
        commandDeg += Math.max(-maxStep, Math.min(maxStep, reachableDeg - commandDeg));
        commandDeg = Math.max(-MAX_ANGLE_DEG, Math.min(MAX_ANGLE_DEG, commandDeg));
        return true;
    }

    /**
     * Same as update(), but aims where the CELL will be relative to the robot when a moving shot
     * arrives (field velocity in in/s, omega in rad/s, flightTimeS from ShotTable). For autonomous
     * shooting while driving; TeleOp keeps using the standing update() above.
     */
    public boolean updateMoving(boolean enabled, double x, double y, double headingRad,
                                double vx, double vy, double omega,
                                double goalX, double goalY, double flightTimeS, double dtSeconds) {
        bearingDeg = reachableDeg = Double.NaN;
        if (!enabled) {
            status = Status.PAUSED;
            return false;
        }
        TurretAim.Solution aim = TurretAim.solve(x, y, headingRad, vx, vy, omega,
                goalX, goalY, PIVOT_FORWARD_IN, PIVOT_LEFT_IN, 0, 1.0, d -> flightTimeS);
        if (!aim.valid || !Double.isFinite(dtSeconds) || dtSeconds <= 0) {
            status = Status.INVALID_POSE;
            return false;
        }
        bearingDeg = aim.angleDeg;
        reachableDeg = TurretAim.reachableAngle(bearingDeg, commandDeg,
                -MAX_ANGLE_DEG, MAX_ANGLE_DEG, WRAP_HYSTERESIS_DEG);
        boolean limited = Math.abs(TurretAim.wrapDeg(reachableDeg - bearingDeg)) > 0.01;
        status = limited ? Status.TRAVEL_LIMIT : Status.TRACKING;
        double maxStep = MAX_COMMAND_RATE_DEG_PER_SEC * Math.min(dtSeconds, 0.05);
        commandDeg += Math.max(-maxStep, Math.min(maxStep, reachableDeg - commandDeg));
        commandDeg = Math.max(-MAX_ANGLE_DEG, Math.min(MAX_ANGLE_DEG, commandDeg));
        return true;
    }

    /** Commanded angle has caught up with the aim (no feedback: the servo may still be moving). */
    public boolean commandOnTarget(double toleranceDeg) {
        return status == Status.TRACKING && Double.isFinite(reachableDeg)
                && Math.abs(reachableDeg - commandDeg) <= toleranceDeg;
    }

    public double servo1Position() { return clamp(NEUTRAL + commandDeg / TURRET_RANGE_DEG); }
    /**
     * Added to servo 2's command (servo position units, 0.001 ~= 0.31 turret degrees). Both
     * servos drive the same turret, so if their 0.5 positions are not exactly aligned through
     * the gears they fight: jitter, heat, and an aim that changes run to run. Tune by
     * unplugging servo 2, noting where servo 1 alone holds the turret, then adjusting this until
     * plugging servo 2 back in does not move or buzz the turret.
     */
    public static double SERVO2_TRIM = 0.0;

    public double servo2Position() { return clamp(servo1Position() + SERVO2_TRIM); }
    private static double clamp(double value) { return Math.max(0.0, Math.min(1.0, value)); }
    public double commandDeg() { return commandDeg; }
    public double bearingDeg() { return bearingDeg; }
    public double reachableDeg() { return reachableDeg; }
    public Status status() { return status; }

    public static double pivotX(double x, double headingRad) {
        return x + PIVOT_FORWARD_IN * Math.cos(headingRad) - PIVOT_LEFT_IN * Math.sin(headingRad);
    }
    public static double pivotY(double y, double headingRad) {
        return y + PIVOT_FORWARD_IN * Math.sin(headingRad) + PIVOT_LEFT_IN * Math.cos(headingRad);
    }
}
