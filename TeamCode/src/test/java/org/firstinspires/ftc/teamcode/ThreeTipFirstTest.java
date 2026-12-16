package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.ThreeTipFirstSequence.Stage.*;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Virtual-clock check of Three Tip First: stage order, feed timing, pickup arrival, paths. */
public final class ThreeTipFirstTest {
    private static int checks;

    public static void main(String[] args) {
        verifySequence();
        verifyLatePickup();
        verifyPickupTolerance(DRIVE_PICKUP1, ThreeTipFirst.PICKUP1);
        verifyPickupTolerance(DRIVE_FLOWER, ThreeTipFirst.FLOWER);
        verifyPaths();
        check(!ThreeTipFirst.mustCenter(28.999), "tracking allowed before final second");
        check(ThreeTipFirst.mustCenter(29), "centering mandatory at 29 seconds");
        System.out.println("ThreeTipFirst: " + checks + " checks passed");
    }

    private static void verifySequence() {
        ThreeTipFirstSequence s = new ThreeTipFirstSequence();
        expect(s, IDLE, false, false, false, false);
        s.start(0);
        // Preload: spin-up 2 s, intake at 2 s, transfer at 2.5 s, depart after 3 s.
        expect(s, SHOT1, false, false, false, true);
        s.update(1.999, true);
        expect(s, SHOT1, false, false, false, true);
        s.update(2, false);
        expect(s, SHOT1, true, false, false, true);
        s.update(2.5, false);
        expect(s, SHOT1, true, true, false, true);
        s.update(3, true);
        expect(s, SHOT1, true, true, false, true);
        s.update(3.001, true);
        expect(s, DRIVE_PICKUP1, true, false, false, true);
        s.update(4, false);
        expect(s, DRIVE_PICKUP1, true, false, false, true);
        // First pickup: no wait, straight back to shoot on arrival; intake off for the return.
        s.update(5, true);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        s.update(7, false);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        // Shot 2: hold 15 s with no feeding, then intake, transfer 1 s later, leave after 3 s.
        s.update(8, true);
        expect(s, SHOT2, false, false, false, true);
        s.update(15, true);
        expect(s, SHOT2, false, false, false, true);
        s.update(22.999, true);
        expect(s, SHOT2, false, false, false, true);
        s.update(23, true);
        expect(s, SHOT2, true, false, false, true);
        s.update(23.999, true);
        expect(s, SHOT2, true, false, false, true);
        s.update(24, true);
        expect(s, SHOT2, true, true, false, true);
        s.update(26, true);
        expect(s, SHOT2, true, true, false, true);
        // Flower: dropdown goes down right after shot 2, 4 s with the intake on.
        // (Virtual clock: on the robot, the 29-second cutoff stops mechanisms before this ends.)
        s.update(26.001, true);
        expect(s, DRIVE_FLOWER, true, false, true, true);
        s.update(28, false);
        expect(s, DRIVE_FLOWER, true, false, true, true);
        s.update(29, true);
        expect(s, FLOWER, true, false, true, true);
        s.update(33, true);
        expect(s, FLOWER, true, false, true, true);
        s.update(33.001, false);
        expect(s, DRIVE_SHOT3, false, false, true, true);
        // Final shot: dropdown raises, 3 s, transfer after 1 s, then done.
        s.update(35, true);
        expect(s, SHOT3, true, false, false, true);
        s.update(36, true);
        expect(s, SHOT3, true, true, false, true);
        s.update(38, true);
        expect(s, SHOT3, true, true, false, true);
        s.update(38.001, true);
        expect(s, DONE, false, false, false, false);
        s.update(50, true);
        expect(s, DONE, false, false, false, false);
    }

    private static void verifyLatePickup() {
        ThreeTipFirstSequence s = new ThreeTipFirstSequence();
        s.start(0);
        s.update(3.5, false);
        s.update(20, false);
        expect(s, DRIVE_PICKUP1, true, false, false, true);
        s.update(22, true);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        near(s.elapsedS(), 0, "return drive starts the moment the pickup is reached");
        // The dropdown sweep at INIT starts from the last command, clamped to its travel.
        near(ThreeTipFirst.dropdownStart(0.83), 0.83, "left DOWN: sweep up from DOWN");
        near(ThreeTipFirst.dropdownStart(0.4), 0.4, "partway: sweep up from there");
        near(ThreeTipFirst.dropdownStart(1.0), 0.83, "beyond DOWN clamps to DOWN");
        near(ThreeTipFirst.dropdownStart(-0.2), 0.0, "below UP clamps to UP");
        near(ThreeTipFirst.dropdownStart(Double.NaN), 0.0, "unknown: command UP");
    }

    private static void verifyPickupTolerance(ThreeTipFirstSequence.Stage stage, Pose target) {
        check(ThreeTipFirst.pickupReached(stage, target, true), "pickup center accepted");
        for (double dx : new double[]{-1.5, 1.5}) {
            for (double dy : new double[]{-1.5, 1.5}) {
                check(ThreeTipFirst.pickupReached(stage,
                        new Pose(target.x() + dx, target.y() + dy, 0), true), "inclusive X/Y box");
            }
        }
        check(!ThreeTipFirst.pickupReached(stage, new Pose(target.x() + 1.501, target.y()), true),
                "outside X rejected");
        check(!ThreeTipFirst.pickupReached(stage, new Pose(target.x(), target.y() - 1.501), true),
                "outside Y rejected");
        check(!ThreeTipFirst.pickupReached(stage, target, false), "stale localization rejected");
        check(!ThreeTipFirst.pickupReached(DRIVE_SHOT2, target, true), "shot drives use normal completion");
        check(!ThreeTipFirst.pickupReached(DRIVE_SHOT3, target, true), "shot drives use normal completion");
    }

    private static void verifyPaths() {
        ThreeTipFirst.Paths paths = new ThreeTipFirst.Paths();
        line(paths.driveToPickup1, 57, 7, 10, 7, "DriveToShoot");
        line(paths.backToShoot, 10, 7, 57, 7, "BackToShoot");
        // Quadratic midpoints: 0.25 * P0 + 0.5 * control + 0.25 * P2.
        curve(paths.driveToFlower, 57, 7, 41.75, 38.25, 10, 48, "line3");
        curve(paths.backToShoot3, 10, 48, 45.25, 41.5, 57, 20, "backTooShoot");
        near(ThreeTipFirst.START.x(), 57, "start X");
        near(ThreeTipFirst.START.y(), 7, "start Y");
        angle(ThreeTipFirst.START.heading(), Math.PI, "start heading -180");
        near(paths.backToShoot.endPose().x(), ThreeTipFirst.SHOT2.x(), "shot 2 X");
        near(paths.backToShoot3.endPose().y(), ThreeTipFirst.SHOT3.y(), "shot 3 Y");
    }

    private static void line(Path path, double x0, double y0, double x1, double y1, String name) {
        curve(path, x0, y0, (x0 + x1) / 2, (y0 + y1) / 2, x1, y1, name);
    }

    private static void curve(Path path, double x0, double y0, double xm, double ym,
                              double x1, double y1, String name) {
        check(path.getSegments().size() == 1, name + " is one segment");
        point(path.get(0), x0, y0, name + " start");
        point(path.get(.5), xm, ym, name + " midpoint");
        point(path.endPose(), x1, y1, name + " end");
        for (double t : new double[]{0, .25, .5, .75, 1}) {
            angle(path.heading(t), Math.PI, name + " holds 180 degrees");
        }
    }

    private static void point(Pose actual, double x, double y, String message) {
        near(actual.x(), x, message + " X");
        near(actual.y(), y, message + " Y");
    }

    private static void expect(ThreeTipFirstSequence s, ThreeTipFirstSequence.Stage stage,
                               boolean intake, boolean transfer, boolean down, boolean shooter) {
        check(s.stage() == stage, "expected " + stage + ", got " + s.stage());
        check(s.intakeOn() == intake, stage + " intake");
        check(s.transferOn() == transfer, stage + " transfer");
        check(s.dropdownDown() == down, stage + " dropdown");
        check(s.shooterOn() == shooter, stage + " shooter");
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
