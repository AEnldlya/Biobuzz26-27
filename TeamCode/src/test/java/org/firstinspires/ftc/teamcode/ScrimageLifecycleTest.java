package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.PathSegment;
import java.util.List;

/** Reset lockout, mirrored paths/net geometry, and mandatory auto centering policy. */
public final class ScrimageLifecycleTest {
    private static int checks;

    public static void main(String[] args) {
        check(!RedGoalDistance.poseAvailable(true, 0, true), "fresh data alone never arms TeleOp");
        check(!RedGoalDistance.poseAvailable(true, 0, false), "unreset/stale pose locked out");
        check(!RedGoalDistance.poseAvailable(true, 1, false), "reset must be followed by a fresh read");
        check(RedGoalDistance.poseAvailable(true, 1, true), "reset plus fresh read enables tracking");
        check(RedGoalDistance.poseAvailable(false, 0, true), "existing other modes retain their startup");

        Pose[] redPoints = {TwoTipRedAuto.START, TwoTipRedAuto.PICKUP1, TwoTipRedAuto.SHOT2,
                TwoTipRedAuto.PICKUP2, TwoTipRedAuto.SHOT3, TwoTipRedAuto.PARK};
        for (Pose red : redPoints) {
            Pose blue = Alliance.BLUE.fromRed(red);
            near(blue.x(), 144 - red.x(), "blue path X");
            near(blue.y(), 144 - red.y(), "blue path Y");
            angle(blue.heading(), red.heading() + Math.PI, "blue heading rotated");
            near(RedGoalDistance.closestNetDistance(red), RedGoalDistance.closestNetDistance(blue, Alliance.BLUE),
                    "blue net distance equals mirrored red distance");
            Pose canonical = Alliance.BLUE.fromRed(blue);
            near(TeleOpShotRegression.rpmForDistance(RedGoalDistance.closestNetDistance(canonical)),
                    TeleOpShotRegression.rpmForDistance(RedGoalDistance.closestNetDistance(red)),
                    "blue autonomous regression selects mirrored RPM");
        }
        Pose blueStart = Alliance.BLUE.fromRed(TwoTipRedAuto.START);
        near(blueStart.x(), 87, "blue start X"); near(blueStart.y(), 137, "blue start Y");
        check(RedGoalDistance.closestCell(blueStart, null, Alliance.BLUE) == Field.CellSide.FAR,
                "blue start aims at blue far net");
        Pose blueReset = Alliance.BLUE.fromRed(RedGoalDistance.driverResetPose(false));
        near(blueReset.x(), 135, "blue Options reset X"); near(blueReset.y(), 137, "blue Options reset Y");
        angle(TwoTipRedAuto.START.heading(), Math.toRadians(-180), "latest export start heading");
        for (Alliance alliance : Alliance.values()) verifyPaths(alliance);

        verifyPickupTolerance(TwoTipRedAutoSequence.Stage.DRIVE_PICKUP1_APPROACH, TwoTipRedAuto.PICKUP1);
        verifyPickupTolerance(TwoTipRedAutoSequence.Stage.DRIVE_PICKUP2, TwoTipRedAuto.PICKUP2);

        check(!TwoTipRedAuto.mustCenter(28.999), "tracking allowed before final second");
        check(TwoTipRedAuto.mustCenter(29), "centering mandatory exactly at 29 seconds");
        check(TwoTipRedAuto.mustCenter(35), "late loop must still center");
        ServoTurretAim aim = new ServoTurretAim();
        for (int i = 0; i < 100; i++) aim.update(true, 1, 0, 0, -48, -1, .02);
        check(aim.commandDeg() > 100, "center test starts away from neutral");
        aim.center();
        near(aim.commandDeg(), 0, "forced center clears mechanical command");
        near(aim.servo1Position(), .5, "forced center restores neutral servo position");
        check(!aim.commandOnTarget(2), "centering is not shooting readiness");
        System.out.println("ScrimageLifecycle: " + checks + " checks passed");
    }

    private static void verifyPickupTolerance(TwoTipRedAutoSequence.Stage stage, Pose target) {
        check(TwoTipRedAuto.pickupReached(Alliance.RED, stage, target, true), "pickup center accepted");
        for (double dx : new double[]{-1.5, 1.5}) {
            for (double dy : new double[]{-1.5, 1.5}) {
                check(TwoTipRedAuto.pickupReached(Alliance.RED, stage,
                        new Pose(target.x() + dx, target.y() + dy, 0), true), "inclusive X/Y box; heading irrelevant");
            }
        }
        check(!TwoTipRedAuto.pickupReached(Alliance.RED, stage,
                new Pose(target.x() + 1.501, target.y()), true), "outside X rejected");
        check(!TwoTipRedAuto.pickupReached(Alliance.RED, stage,
                new Pose(target.x(), target.y() - 1.501), true), "outside Y rejected");
        check(!TwoTipRedAuto.pickupReached(Alliance.RED, stage, target, false), "stale localization rejected");
        check(!TwoTipRedAuto.pickupReached(Alliance.BLUE, stage, target, true), "blue unchanged");
        check(!TwoTipRedAuto.pickupReached(Alliance.RED, TwoTipRedAutoSequence.Stage.DRIVE_SHOT2,
                target, true), "shooting path cannot use pickup tolerance");
    }

    private static void verifyPaths(Alliance alliance) {
        TwoTipRedAuto.Paths paths = new TwoTipRedAuto.Paths(alliance);
        boolean latestRed = alliance == Alliance.RED;
        double shot2Y = latestRed ? 123.949 : 125.933;
        double pickup2Y = latestRed ? 128.974 : 127.600;
        double shot3Y = latestRed ? 127.600 : 125.933;
        List<PathSegment> pickup = paths.driveToPickup1.getSegments();
        check(pickup.size() == (latestRed ? 2 : 1), "only red chains both first-pickup legs");
        point(pickup.get(0).get(0), alliance, 57, 7, "pickup launch");
        point(pickup.get(0).endPose(), alliance, 30.333, 8, "approach endpoint");
        if (latestRed) {
            point(pickup.get(1).get(0), alliance, 30.333, 8, "chained second leg launch");
            pose(paths.driveToPickup1.endPose(), TwoTipRedAuto.PICKUP1, "red chained pickup endpoint");
        }
        for (double t : new double[]{0, .5, 1}) {
            angle(pickup.get(0).heading(t),
                    alliance.fromRed(new Pose(0, 0, Math.PI)).heading(), "approach holds 180 degrees");
        }
        check(paths.line2.getSegments().size() == 1, "line2 geometry retained for blue and the red chain");
        point(paths.line2.get(0), alliance, 30.333, 8, "line2 launch");
        pose(paths.line2.endPose(), alliance.fromRed(TwoTipRedAuto.PICKUP1), "pickup endpoint");
        List<PathSegment> exit = paths.exitPickup1.getSegments();
        check(exit.size() == 2, "exit includes constant-heading line and tangent cubic");
        point(exit.get(0).get(0), alliance, 9, 8, "exit launch matches pickup");
        point(exit.get(0).get(1), alliance, 17.056, 17.561, "exit line endpoint");
        angle(exit.get(0).heading(.5), alliance.fromRed(new Pose(0, 0, Math.PI)).heading(),
                "exit line constant heading");
        point(exit.get(1).get(.5), alliance, latestRed ? 36.115875 : 38.365875, latestRed ? 76.083 : 76.331,
                "red revised exit / blue original exit");
        pose(paths.exitPickup1.endPose(), alliance.fromRed(new Pose(38.333, shot2Y,
                Math.atan2(shot2Y - 116.986, 38.333 - (latestRed ? 19.723 : 25.723)))), "shot 2 tangent");

        point(paths.pathToPickup3.get(0), alliance, 38.333, shot2Y, "second pickup launch");
        point(paths.pathToPickup3.get(.5), alliance, 45.11925, latestRed ? 120.73075 : 120.88325,
                "pickup quadratic control");
        pose(paths.pathToPickup3.endPose(), alliance.fromRed(new Pose(48.144, pickup2Y,
                Math.atan2(141.000 - pickup2Y, 48.333 - 48.144))), "second pickup endpoint");
        point(paths.pathToShoot3.get(0), alliance, 48.144, pickup2Y, "third shot launch");
        point(paths.pathToShoot3.get(.5), alliance, 44.98575, latestRed ? 121.6435 : 120.88325,
                "return quadratic control");
        pose(paths.pathToShoot3.endPose(), alliance.fromRed(new Pose(38.333, shot3Y,
                Math.atan2(140.667 - shot3Y, 48.333 - 38.333))), "third shot endpoint");
        for (double t : new double[]{0, .25, .5, .75, 1}) {
            facing(paths.pathToPickup3, t, alliance, 48.333, 141.000);
            facing(paths.pathToShoot3, t, alliance, 48.333, 140.667);
        }
        speed(paths.pathToPickup3, 10);
        speed(paths.pathToShoot3, 9);
        check(paths.park.getSegments().size() == 1, "parking is the final line7");
        point(paths.park.get(0), alliance, 38.333, shot3Y, "parking launch");
        pose(paths.park.endPose(), alliance.fromRed(new Pose(10.667, 99,
                Math.atan2(99 - shot3Y, 10.667 - 38.333) + Math.PI)), "parking endpoint and reverse heading");
    }

    private static void facing(com.pedropathing.paths.Path path, double t,
                               Alliance alliance, double x, double y) {
        Pose target = alliance.fromRed(new Pose(x, y));
        Pose at = path.get(t);
        angle(path.heading(t), Math.atan2(target.y() - at.y(), target.x() - at.x()), "facing-point heading");
    }

    private static void speed(com.pedropathing.paths.Path path, double expected) {
        double original = org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxVelocityConstraint.get();
        check(path.modifiers.size() == 1, "one explicit path speed constraint");
        try {
            path.modifiers.get(0).apply();
            near(org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxVelocityConstraint.get(),
                    expected, "export speed limit in inches/second");
        } finally {
            path.modifiers.get(0).revert();
        }
        check(Double.compare(org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxVelocityConstraint.get(),
                original) == 0, "speed limit restores after path (including an unbounded default)");
    }

    private static void point(Pose actual, Alliance alliance, double x, double y, String message) {
        Pose expected = alliance.fromRed(new Pose(x, y));
        near(actual.x(), expected.x(), message + " X");
        near(actual.y(), expected.y(), message + " Y");
    }

    private static void pose(Pose actual, Pose expected, String message) {
        near(actual.x(), expected.x(), message + " X");
        near(actual.y(), expected.y(), message + " Y");
        angle(actual.heading(), expected.heading(), message + " heading");
    }

    private static void angle(double actual, double expected, String message) {
        near(TurretAim.wrapDeg(Math.toDegrees(actual - expected)), 0, message);
    }

    private static void near(double value, double expected, String message) {
        check(Double.isFinite(value) && Math.abs(value - expected) < 1e-7, message + ": " + value);
    }
    private static void check(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }
}
