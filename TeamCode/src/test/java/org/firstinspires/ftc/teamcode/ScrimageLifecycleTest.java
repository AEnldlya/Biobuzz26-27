package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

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
                TwoTipRedAuto.PARK};
        for (Pose red : redPoints) {
            Pose blue = Alliance.BLUE.fromRed(red);
            near(blue.x(), 144 - red.x(), "blue path X");
            near(blue.y(), 144 - red.y(), "blue path Y");
            near(TurretAim.wrapDeg(Math.toDegrees(blue.heading() - red.heading())), -180, "blue heading rotated");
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

    private static void near(double value, double expected, String message) {
        check(Double.isFinite(value) && Math.abs(value - expected) < 1e-7, message + ": " + value);
    }
    private static void check(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }
}
