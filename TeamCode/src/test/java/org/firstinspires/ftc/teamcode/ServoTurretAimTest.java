package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Deterministic servo mapping and moving-robot geometry checks; no motors are run. */
public final class ServoTurretAimTest {
    private static int checks;

    public static void main(String[] args) {
        Pose options = RedGoalDistance.driverResetPose(false);
        Pose share = RedGoalDistance.driverResetPose(true);
        near(options.x(), 9.0, "Options reset X: half of the 18 in length");
        near(options.y(), 7.0, "Options reset Y: half of the 14 in width");
        near(share.x(), 9.0, "Share reset X");
        near(share.y(), 137.0, "Share reset Y");
        // Options/Share must agree with the Gamepad 2 corner resets for the same corners.
        Pose cornerA = RedGoalDistance.cornerPose(Math.PI, false, false);
        Pose cornerX = RedGoalDistance.cornerPose(Math.PI, false, true);
        near(cornerA.x(), options.x(), "A corner X matches Options");
        near(cornerA.y(), options.y(), "A corner Y matches Options");
        near(cornerX.x(), share.x(), "X corner X matches Share");
        near(cornerX.y(), share.y(), "X corner Y matches Share");
        near(options.heading(), Math.PI, "Options resets heading to 180 degrees");
        near(share.heading(), Math.PI, "Share resets heading to 180 degrees");
        ServoTurretAim aim = new ServoTurretAim();
        near(aim.servo1Position(), .5, "servo 1 forward neutral");
        near(aim.servo2Position(), .5, "servo 2 forward neutral");
        near(ServoTurretAim.TURRET_RANGE_DEG / 2, 156.41379666, "ratio is turret turns per servo turn");
        near(ServoTurretAim.MAX_ANGLE_DEG, 156.41379666, "original calibrated endpoints restored");
        check(aim.status() == ServoTurretAim.Status.WAITING_FOR_START, "no auto movement during init");

        // Fixed field goal while the chassis rotates; the turret cancels chassis heading.
        settle(aim, 0, 0, 0, 0, -48);
        near(aim.commandDeg(), 90, "clockwise 90 degrees");
        near(aim.servo1Position(), .5 + 90 / (360 * .868965537), "servo 1 increases clockwise");
        near(aim.servo2Position(), .5 + 90 / (360 * .868965537), "servo 2 increases clockwise");
        settle(aim, 0, 0, -90, 0, -48);
        near(aim.commandDeg(), 0, "clockwise chassis turn brings turret back forward");
        settle(aim, 0, 0, 0, 0, 48);
        near(aim.commandDeg(), -90, "counterclockwise aim");
        check(aim.servo1Position() < .5 && aim.servo2Position() < .5, "both commands decrease counterclockwise");
        settle(aim, 0, 0, 0, 48, 0);
        near(aim.commandDeg(), 0, "straight-ahead target");
        settle(aim, 0, 48, 0, 48, 0);
        near(aim.commandDeg(), 45, "translation updates bearing");

        Pose goal = Field.cellAimPoint(Alliance.RED, Field.CellSide.AUDIENCE);
        for (int i = 0; i < 200; i++) aim.update(true, 57, 7, Math.PI, goal.x(), goal.y(), .02);
        near(ServoTurretAim.pivotX(57, Math.PI), 58.0, "pivot 1 in behind center moves toward field +X at heading 180");
        near(ServoTurretAim.pivotY(7, Math.PI), 7, "start pivot Y");
        near(aim.commandDeg(), 91.432096184164635, "measured pivot requires about 91.43 CW, no extra 90-degree offset");
        near(RedGoalDistance.distanceFromTurret(new Pose(57, 7, Math.PI), goal), 50.015622559356395, "display uses same pivot as aim");
        check(aim.servo1Position() > .79 && aim.servo1Position() < .80, "starting servo 1 position");
        near(aim.servo1Position(), aim.servo2Position(), "paired positions match at starting aim");
        check(RedGoalDistance.closestRedCell(new Pose(57, 7)) == Field.CellSide.AUDIENCE, "starting nearest goal");
        check(RedGoalDistance.closestRedCell(new Pose(57, 130)) == Field.CellSide.FAR, "switch to far cell across field");
        check(RedGoalDistance.closestRedCell(new Pose(57, 72)) == Field.CellSide.AUDIENCE, "deterministic equal-distance tie");
        check(RedGoalDistance.closestRedCell(new Pose(57, 72, Math.PI / 2)) == Field.CellSide.AUDIENCE, "nearest uses rear pivot when facing north");
        check(RedGoalDistance.closestRedCell(new Pose(57, 72, -Math.PI / 2)) == Field.CellSide.FAR, "nearest uses rear pivot when facing south");

        // Midline hysteresis: keep the current CELL until the other is clearly closer.
        Field.CellSide far = Field.CellSide.FAR, audience = Field.CellSide.AUDIENCE;
        check(RedGoalDistance.closestRedCell(new Pose(57, 70, Math.PI), far) == far,
                "4 in closer is not enough to leave the far CELL");
        check(RedGoalDistance.closestRedCell(new Pose(57, 66, Math.PI), far) == audience,
                "12 in closer switches to the audience CELL");
        check(RedGoalDistance.closestRedCell(new Pose(57, 74, Math.PI), audience) == audience,
                "4 in closer is not enough to leave the audience CELL");
        check(RedGoalDistance.closestRedCell(new Pose(57, 78, Math.PI), audience) == far,
                "12 in closer switches to the far CELL");
        Field.CellSide kept = null;
        int switches = 0;
        for (int i = 0; i < 200; i++) {
            Field.CellSide next = RedGoalDistance.closestRedCell(
                    new Pose(30, 72 + (i % 2 == 0 ? 0.5 : -0.5), Math.PI), kept);
            if (kept != null && next != kept) switches++;
            kept = next;
        }
        check(switches == 0, "odometry noise at the midline does not flip the goal");

        double held = aim.commandDeg();
        check(!aim.update(false, 0, 0, 0, 48, 0, .02), "pause prevents writes");
        near(aim.commandDeg(), held, "pause holds command");
        check(aim.status() == ServoTurretAim.Status.PAUSED, "pause reported");
        check(!aim.update(true, Double.NaN, 0, 0, 48, 0, .02), "unavailable pose prevents writes");
        near(aim.commandDeg(), held, "invalid pose holds command");
        check(aim.status() == ServoTurretAim.Status.INVALID_POSE, "invalid pose reported");
        check(!aim.update(true, 0, 0, Double.POSITIVE_INFINITY, 48, 0, .02), "nonfinite heading rejected");
        check(!aim.update(true, 1.5, 0, 0, 0, 0, .02), "undefined bearing at pivot rejected");
        check(!aim.update(true, 0, 0, 0, 48, 0, Double.NaN), "invalid time rejected");

        // Delay and re-enable cannot jump the turret across its whole range.
        ServoTurretAim rate = new ServoTurretAim();
        stepFromPivot(rate, 0, 0, 0, 0, -48, .02);
        double perLoop = ServoTurretAim.MAX_COMMAND_RATE_DEG_PER_SEC * .02;
        near(rate.commandDeg(), perLoop, "command rate limit per 20 ms loop");
        stepFromPivot(rate, 0, 0, 0, 0, -48, 100);
        near(rate.commandDeg(), perLoop + ServoTurretAim.MAX_COMMAND_RATE_DEG_PER_SEC * .05,
                "long pause caps the command step at 50 ms of travel");
        settle(rate, 0, 0, 0, -48, -1);
        near(rate.commandDeg(), ServoTurretAim.MAX_ANGLE_DEG, "rear goal clamps at clockwise stop");
        near(rate.servo1Position(), 1.0, "servo 1 original calibrated endpoint");
        near(rate.servo2Position(), 1.0, "servo 2 original calibrated endpoint");
        check(rate.status() == ServoTurretAim.Status.TRAVEL_LIMIT, "unreachable goal clearly reported");
        for (int i = 0; i < 100; i++) stepFromPivot(rate, 0, 0, 0, -48, i % 2 == 0 ? .01 : -.01, .02);
        near(rate.commandDeg(), ServoTurretAim.MAX_ANGLE_DEG, "heading wrap noise does not sweep turret");
        settle(rate, 0, 0, 0, -48, 48);
        near(rate.commandDeg(), -135, "target re-enters reachable travel after chassis moves");
        check(rate.status() == ServoTurretAim.Status.TRACKING, "tracking resumes within limits");

        for (int heading = -720; heading <= 720; heading += 5) {
            rate.update(true, 0, 0, Math.toRadians(heading), 48, 12, .02);
            check(rate.servo1Position() >= 0 && rate.servo1Position() <= 1
                    && rate.servo2Position() >= 0 && rate.servo2Position() <= 1, "commands stay in servo travel");
            near(rate.servo1Position(), rate.servo2Position(), "same-direction outputs remain synchronized");
        }
        for (boolean moving : new boolean[]{false, true}) {
            verifyDirectTracking(1, moving);
            verifyDirectTracking(-1, moving);
            verifyResetDuringMove(1, moving);
            verifyResetDuringMove(-1, moving);
        }
        verifyMotorTravel();
        System.out.println("ServoTurretAim: " + checks + " checks passed");
    }

    private static void verifyDirectTracking(int side, boolean moving) {
        ServoTurretAim aim = new ServoTurretAim();
        for (int i = 0; i < 100; i++) bearingStep(aim, side * 170, moving);
        near(aim.commandDeg(), side * ServoTurretAim.MAX_ANGLE_DEG, "at calibrated stop");
        for (int i = 0; i < 20; i++) bearingStep(aim, i % 2 == 0 ? 179.99 : -179.99, moving);
        near(aim.commandDeg(), side * ServoTurretAim.MAX_ANGLE_DEG, "rear noise holds existing stop");

        bearingStep(aim, -side * 130, moving);
        near(aim.reachableDeg(), -side * 130, "current target selected directly");
        check(!aim.commandOnTarget(2), "not ready before command reaches target");
        for (int i = 0; i < 5; i++) bearingStep(aim, -side * 130, moving);
        double previous = aim.commandDeg();
        bearingStep(aim, side * 140, moving);
        near(aim.reachableDeg(), side * 140, "changed target replaces opposite-side target immediately");
        check(side * (aim.commandDeg() - previous) > 0, "command immediately reverses toward live target");
        check(side * aim.commandDeg() > 0, "no forced visit to neutral or opposite endpoint");
        for (int i = 0; i < 100; i++) {
            previous = aim.commandDeg();
            bearingStep(aim, side * 140, moving);
            check(Math.abs(aim.commandDeg() - previous) <=
                    ServoTurretAim.MAX_COMMAND_RATE_DEG_PER_SEC * .02 + 1e-7, "restored slew limit");
            near(aim.servo1Position(), aim.servo2Position(), "paired servo commands remain matched");
        }
        near(aim.commandDeg(), side * 140, "live target reached");
        check(aim.commandOnTarget(2), "readiness resumes at live target");
    }

    private static void verifyResetDuringMove(int side, boolean moving) {
        ServoTurretAim aim = new ServoTurretAim();
        for (int i = 0; i < 100; i++) bearingStep(aim, side * 170, moving);
        bearingStep(aim, -side * 130, moving);
        double held = aim.commandDeg();
        aim.resetTracking();
        near(aim.commandDeg(), held, "field reset preserves mechanical turret command");
        check(!aim.commandOnTarget(2), "reset clears readiness");
        check(!aim.update(true, Double.NaN, 0, 0, 48, 0, .02), "reset waits for fresh pose");
        near(aim.commandDeg(), held, "missing pose holds position");
        bearingStep(aim, side * 100, moving);
        near(aim.reachableDeg(), side * 100, "fresh pose selects new target without a stored sweep");
        for (int i = 0; i < 100; i++) bearingStep(aim, side * 100, moving);
        near(aim.commandDeg(), side * 100, "either reset settles at current target");
    }

    private static void bearingStep(ServoTurretAim aim, double bearing, boolean moving) {
        double gx = 48 * Math.cos(Math.toRadians(bearing));
        double gy = -48 * Math.sin(Math.toRadians(bearing));
        double x = -ServoTurretAim.PIVOT_FORWARD_IN;
        if (moving) aim.updateMoving(true, x, 0, 0, 0, 0, 0, gx, gy, .5, .02);
        else aim.update(true, x, 0, 0, gx, gy, .02);
    }

    private static void verifyMotorTravel() {
        for (int side : new int[]{-1, 1}) {
            near(TurretAim.reachableAngle(-side * 160, side * 180, -180, 180, 15),
                    -side * 160, "motor direct mechanical target");
            near(TurretAim.reachableAngle(side * 179, side * 80, -180, 180, 15),
                    side * 179, "motor immediately follows new target without latched sweep");
        }
    }

    private static void settle(ServoTurretAim aim, double x, double y, double headingDeg, double gx, double gy) {
        for (int i = 0; i < 200; i++) stepFromPivot(aim, x, y, headingDeg, gx, gy, .02);
    }
    private static void stepFromPivot(ServoTurretAim aim, double px, double py, double headingDeg,
                                      double gx, double gy, double dt) {
        double h = Math.toRadians(headingDeg);
        double x = px - ServoTurretAim.PIVOT_FORWARD_IN * Math.cos(h) + ServoTurretAim.PIVOT_LEFT_IN * Math.sin(h);
        double y = py - ServoTurretAim.PIVOT_FORWARD_IN * Math.sin(h) - ServoTurretAim.PIVOT_LEFT_IN * Math.cos(h);
        aim.update(true, x, y, h, gx, gy, dt);
    }
    private static void near(double actual, double expected, String name) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-7, name + ": " + actual);
    }
    private static void check(boolean pass, String name) {
        checks++;
        if (!pass) throw new AssertionError(name);
    }
}
