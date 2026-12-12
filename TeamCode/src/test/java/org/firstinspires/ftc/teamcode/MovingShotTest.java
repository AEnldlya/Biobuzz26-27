package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.AutoFire.Hold;
import static org.firstinspires.ftc.teamcode.ServoTurretAim.Status;

/** Shooting while moving: turret lead geometry and the TeleOp auto-fire decision. */
public final class MovingShotTest {
    private static int checks;
    // Robot X that puts the turret pivot on the origin at heading 0.
    private static final double X0 = -ServoTurretAim.PIVOT_FORWARD_IN;

    public static void main(String[] args) {
        leadGeometry();
        ballLandsOnGoal();
        latencyLeadsTurns();
        autoFireRules();
        System.out.println("MovingShot: " + checks + " checks passed");
    }

    private static void leadGeometry() {
        ServoTurretAim aim = new ServoTurretAim();
        // Goal 48 in straight ahead. Standing still: no lead, same as the standing aim.
        settle(aim, 0, 0, 0, 1.0, 0);
        near(aim.bearingDeg(), 0, "standing: aim straight at the goal");
        near(aim.leadDistanceIn(), 0, "standing: shot distance unchanged");
        near(aim.flightTimeS(), 1.0, "moving aim reports its flight time");

        // Strafing LEFT (+y) at 20 in/s for a 1 s flight: the ball drifts 20 in left, so aim
        // 20 in right of the goal, i.e. clockwise, and the shot is longer.
        settle(aim, 0, 20, 0, 1.0, 0);
        near(aim.bearingDeg(), Math.toDegrees(Math.atan2(20, 48)), "strafe left leads clockwise");
        near(aim.leadDistanceIn(), Math.hypot(48, 20) - 48, "strafe lengthens the aimed shot");
        settle(aim, 0, -20, 0, 1.0, 0);
        near(aim.bearingDeg(), -Math.toDegrees(Math.atan2(20, 48)), "strafe right leads counterclockwise");

        // Driving straight at the goal: same direction, shorter shot. Away: longer.
        settle(aim, 20, 0, 0, 1.0, 0);
        near(aim.bearingDeg(), 0, "approach keeps the bearing");
        near(aim.leadDistanceIn(), -20, "approach shortens the shot by speed x flight time");
        settle(aim, -20, 0, 0, 1.0, 0);
        near(aim.leadDistanceIn(), 20, "backing away lengthens the shot");

        // Lead gain 0 turns compensation off entirely.
        for (int i = 0; i < 200; i++) {
            aim.updateMoving(true, X0, 0, 0, 0, 20, 0, 48, 0, 0, 0, d -> 1.0, .02);
        }
        near(aim.bearingDeg(), 0, "lead gain 0 aims straight at the goal");
        near(aim.leadDistanceIn(), 0, "lead gain 0 keeps the actual distance");

        // Pausing or bad data drops the lead so the shot distance falls back to the actual one.
        settle(aim, 0, 20, 0, 1.0, 0);
        check(aim.leadDistanceIn() > 1, "lead present before pause");
        aim.updateMoving(false, X0, 0, 0, 0, 20, 0, 48, 0, 0, 1, d -> 1.0, .02);
        near(aim.leadDistanceIn(), 0, "pause clears the lead");
        check(!aim.updateMoving(true, X0, 0, 0, Double.NaN, 20, 0, 48, 0, 0, 1, d -> 1.0, .02),
                "bad velocity holds the turret");
        near(aim.leadDistanceIn(), 0, "bad velocity clears the lead");
        check(aim.status() == Status.INVALID_POSE, "bad velocity is reported");
    }

    /** Physics check: aimed shot + the velocity the ball inherits ends exactly at the goal. */
    private static void ballLandsOnGoal() {
        double[][] cases = {
                // x, y, heading deg, vx, vy, goalX, goalY, flight s
                {57, 7, 180, 0, 25, 40, 64, 1.0},
                {80, 30, 135, -18, 12, 40, 64, 0.8},
                {30, 100, -60, 5, -10, 40, 64, 1.2},
                {60, 60, 90, 35, 0, 40, 64, 1.0},
        };
        for (double[] c : cases) {
            ServoTurretAim aim = new ServoTurretAim();
            double h = Math.toRadians(c[2]);
            double t = c[7];
            for (int i = 0; i < 400; i++) {
                aim.updateMoving(true, c[0], c[1], h, c[3], c[4], 0, c[5], c[6], 0, 1, d -> t, .02);
            }
            check(aim.status() == Status.TRACKING, "case reachable: " + aim.status());
            double px = ServoTurretAim.pivotX(c[0], h);
            double py = ServoTurretAim.pivotY(c[1], h);
            double shotRange = Math.hypot(c[5] - px, c[6] - py) + aim.leadDistanceIn();
            // Turret angle is clockwise from robot front; field direction is CCW.
            double direction = h - Math.toRadians(aim.commandDeg());
            double landX = px + shotRange * Math.cos(direction) + c[3] * t;
            double landY = py + shotRange * Math.sin(direction) + c[4] * t;
            near(landX, c[5], 1e-6, "ball lands on goal X");
            near(landY, c[6], 1e-6, "ball lands on goal Y");
        }
    }

    private static void latencyLeadsTurns() {
        // Spinning counterclockwise at 90 deg/s: the goal swings clockwise relative to the robot,
        // so with latency the turret aims further clockwise to cover servo lag.
        ServoTurretAim aim = new ServoTurretAim();
        double omega = Math.toRadians(90);
        aim.updateMoving(true, X0, 0, 0, 0, 0, omega, 48, 0, 0, 1, d -> 1.0, .02);
        double noLatency = aim.bearingDeg();
        aim.updateMoving(true, X0, 0, 0, 0, 0, omega, 48, 0, 0.1, 1, d -> 1.0, .02);
        double lead = aim.bearingDeg() - noLatency;
        check(lead > 8 && lead < 10, "0.1 s latency at 90 deg/s leads about 9 deg CW: " + lead);
        aim.updateMoving(true, X0, 0, 0, 0, 0, -omega, 48, 0, 0.1, 1, d -> 1.0, .02);
        check(aim.bearingDeg() < -5, "clockwise spin leads counterclockwise: " + aim.bearingDeg());
    }

    private static void autoFireRules() {
        double speedLimit = AutoFire.MAX_SPEED_IN_PER_S;
        double turnLimit = AutoFire.MAX_TURN_DEG_PER_S;
        double far = AutoFire.MAX_DISTANCE_IN;
        check(fire(true, false, true, true, true, Status.TRACKING, true, 48, 0, 0) == Hold.NONE,
                "standing, aimed and at speed: fire");
        check(fire(true, false, true, true, true, Status.TRACKING, true, 60, speedLimit - 1, turnLimit - 1)
                == Hold.NONE, "driving and turning inside the limits: fire");
        check(fire(true, false, true, true, true, Status.TRACKING, true, 48, 0, -(turnLimit - 1))
                == Hold.NONE, "clockwise turn inside the limit: fire");

        check(fire(false, false, true, true, true, Status.TRACKING, true, 48, 0, 0) == Hold.OFF, "disarmed");
        check(fire(true, true, true, true, true, Status.TRACKING, true, 48, 0, 0) == Hold.STOP_HELD,
                "left trigger always stops feeding");
        check(fire(true, false, false, true, true, Status.TRACKING, true, 48, 0, 0) == Hold.NO_POSITION,
                "no position");
        check(fire(true, false, true, true, true, Status.TRACKING, true, Double.NaN, 0, 0) == Hold.NO_POSITION,
                "no shot distance");
        check(fire(true, false, true, true, true, Status.TRACKING, true, 48, Double.NaN, 0) == Hold.NO_POSITION,
                "no velocity");
        check(fire(true, false, true, false, false, Status.TRACKING, true, 48, 0, 0) == Hold.SHOOTER_OFF,
                "shooter off");
        check(fire(true, false, true, true, true, Status.PAUSED, false, 48, 0, 0) == Hold.TURRET_PAUSED,
                "turret paused");
        check(fire(true, false, true, true, true, Status.TRACKING, true, far + 1, 0, 0) == Hold.TOO_FAR,
                "beyond the RPM cap");
        check(fire(true, false, true, true, true, Status.TRACKING, true, 48, speedLimit + 1, 0) == Hold.TOO_FAST,
                "driving too fast");
        check(fire(true, false, true, true, true, Status.TRACKING, true, 48, 0, -(turnLimit + 1))
                == Hold.TURNING_TOO_FAST, "turning too fast either way");
        check(fire(true, false, true, true, true, Status.TRAVEL_LIMIT, false, 48, 0, 0) == Hold.TURRET_LIMIT,
                "goal outside turret travel");
        check(fire(true, false, true, true, true, Status.TRACKING, false, 48, 0, 0) == Hold.TURRET_AIMING,
                "turret not settled");
        check(fire(true, false, true, true, true, Status.INVALID_POSE, true, 48, 0, 0) == Hold.TURRET_AIMING,
                "turret without a solution");
        check(fire(true, false, true, true, false, Status.TRACKING, true, 48, 0, 0) == Hold.SHOOTER_RECOVERING,
                "flywheels recovering between balls");
    }

    private static Hold fire(boolean armed, boolean stop, boolean position, boolean shooterOn,
                             boolean ready, Status turret, boolean onTarget, double distance,
                             double speed, double turn) {
        return AutoFire.check(armed, stop, position, shooterOn, ready, turret, onTarget, distance,
                speed, turn);
    }

    /** Pivot at the origin facing +x, goal 48 in ahead. */
    private static void settle(ServoTurretAim aim, double vx, double vy, double omega,
                               double flight, double latency) {
        for (int i = 0; i < 200; i++) {
            aim.updateMoving(true, X0, 0, 0, vx, vy, omega, 48, 0, latency, 1, d -> flight, .02);
        }
    }

    private static void near(double actual, double expected, String name) {
        near(actual, expected, 1e-7, name);
    }
    private static void near(double actual, double expected, double tolerance, String name) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < tolerance, name + ": " + actual);
    }
    private static void check(boolean pass, String name) {
        checks++;
        if (!pass) throw new AssertionError(name);
    }
}
