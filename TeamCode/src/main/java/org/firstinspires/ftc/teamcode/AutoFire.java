package org.firstinspires.ftc.teamcode;

/**
 * TeleOp auto-fire: the transfer runs whenever a shot would go in, so every ball the intake picks
 * up goes straight through to the shooter, standing still or driving. There is no ball sensor:
 * the transfer simply stops as soon as any check below fails, and the next ball waits inside
 * until the shot is good again (e.g. the flywheels recover after each ball). Pure decision logic,
 * checked without robot hardware in AutoFireTest.
 */
public final class AutoFire {
    /** Faster than this, the lead depends too much on the flight-time estimate to trust. */
    public static double MAX_SPEED_IN_PER_S = 40.0;
    /** Faster turning than this outruns the servo turret's aim. */
    public static double MAX_TURN_DEG_PER_S = 120.0;
    /** Shot RPM is capped beyond this distance, so farther shots fall short. */
    public static double MAX_DISTANCE_IN = TeleOpShotRegression.SPEED_CAP_DISTANCE_IN;

    public enum Hold {
        NONE("FIRING: any ball goes straight to the shooter"),
        OFF("auto-fire off (Gamepad 1 B turns it on)"),
        STOP_HELD("left trigger held"),
        NO_POSITION("no position: reset on a wall or corner first"),
        SHOOTER_OFF("shooter off (press Y or B)"),
        TURRET_PAUSED("turret paused (Gamepad 2 Share resumes)"),
        TOO_FAR("too far from the goal"),
        TOO_FAST("driving too fast to aim"),
        TURNING_TOO_FAST("turning too fast to aim"),
        TURRET_LIMIT("goal outside turret travel: turn the robot"),
        TURRET_AIMING("turret still aiming"),
        SHOOTER_RECOVERING("flywheels getting to speed");

        public final String text;
        Hold(String text) { this.text = text; }
    }

    private AutoFire() { }

    /**
     * The first reason not to feed right now, or NONE to run the transfer.
     * Distance is the (lead-adjusted) shot distance; speed is smoothed field speed in in/s;
     * turn rate is in deg/s either direction.
     */
    public static Hold check(boolean armed, boolean stopHeld, boolean positionValid,
                             boolean shooterOn, boolean shooterReady,
                             ServoTurretAim.Status turret, boolean turretOnTarget,
                             double shotDistanceIn, double speedInPerS, double turnDegPerS) {
        if (!armed) return Hold.OFF;
        if (stopHeld) return Hold.STOP_HELD;
        if (!positionValid || !Double.isFinite(shotDistanceIn) || !Double.isFinite(speedInPerS)
                || !Double.isFinite(turnDegPerS)) return Hold.NO_POSITION;
        if (!shooterOn) return Hold.SHOOTER_OFF;
        if (turret == ServoTurretAim.Status.PAUSED) return Hold.TURRET_PAUSED;
        if (shotDistanceIn > MAX_DISTANCE_IN) return Hold.TOO_FAR;
        if (speedInPerS > MAX_SPEED_IN_PER_S) return Hold.TOO_FAST;
        if (Math.abs(turnDegPerS) > MAX_TURN_DEG_PER_S) return Hold.TURNING_TOO_FAST;
        if (turret == ServoTurretAim.Status.TRAVEL_LIMIT) return Hold.TURRET_LIMIT;
        if (turret != ServoTurretAim.Status.TRACKING || !turretOnTarget) return Hold.TURRET_AIMING;
        if (!shooterReady) return Hold.SHOOTER_RECOVERING;
        return Hold.NONE;
    }
}
