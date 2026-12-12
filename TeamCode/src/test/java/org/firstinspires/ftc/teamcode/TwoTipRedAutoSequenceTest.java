package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.TwoTipRedAutoSequence.Stage.*;

/** Virtual-clock test of the entire auto, including exact feed boundaries and path arrivals. */
public final class TwoTipRedAutoSequenceTest {
    private static int checks;

    public static void main(String[] args) {
        TwoTipRedAutoSequence s = new TwoTipRedAutoSequence();
        expect(s, IDLE, false, false, false, false);
        s.start(0);
        expect(s, SHOT1, false, false, false, true);
        s.update(1.999, true); // Arrival flags cannot skip shooting waits.
        expect(s, SHOT1, false, false, false, true);
        s.update(2, false);
        expect(s, SHOT1, true, false, false, true);
        s.update(2.999, false);
        expect(s, SHOT1, true, false, false, true);
        s.update(3, false);
        expect(s, SHOT1, true, true, false, true);
        s.update(4.499, false);
        expect(s, SHOT1, true, true, false, true);
        s.update(4.5, false);
        expect(s, DRIVE_PICKUP1, true, false, false, true);
        s.update(7.999, false);
        expect(s, DRIVE_PICKUP1, true, false, false, true);
        s.update(8, true);
        expect(s, PICKUP1, true, false, false, true);
        s.update(8.999, true);
        expect(s, PICKUP1, true, false, false, true);
        s.update(9, false);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        s.update(14.999, false);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        s.update(15, true);
        expect(s, SHOT2, true, false, true, true);
        near(s.elapsedS(), 0, "shot 2 wait starts at arrival, not at drive launch");
        s.update(15.999, true);
        expect(s, SHOT2, true, false, true, true);
        s.update(16, false);
        expect(s, SHOT2, true, true, true, true);
        s.update(17.799, false);
        expect(s, SHOT2, true, true, true, true);
        s.update(17.8, false);
        expect(s, PARK, false, false, false, true);
        s.update(19.999, false);
        expect(s, PARK, false, false, false, true);
        s.update(20, true);
        expect(s, DONE, false, false, false, false);
        s.update(40, true);
        expect(s, DONE, false, false, false, false);

        // A missed loop must not feed while the robot starts the next path.
        TwoTipRedAutoSequence delayed = new TwoTipRedAutoSequence();
        delayed.start(0);
        delayed.update(5.5, false);
        expect(delayed, DRIVE_PICKUP1, true, false, false, true);
        delayed.update(20, false);
        expect(delayed, DRIVE_PICKUP1, true, false, false, true);
        delayed.update(21, true);
        near(delayed.elapsedS(), 0, "late pickup receives its entire dwell");
        System.out.println("TwoTipRedAutoSequence: " + checks + " checks passed");
    }

    private static void expect(TwoTipRedAutoSequence s, TwoTipRedAutoSequence.Stage stage,
                               boolean intake, boolean transfer, boolean down, boolean shooter) {
        check(s.stage() == stage, "expected " + stage + ", got " + s.stage());
        check(s.intakeOn() == intake, stage + " intake");
        check(s.transferOn() == transfer, stage + " transfer");
        check(s.dropdownDown() == down, stage + " dropdown");
        check(s.shooterOn() == shooter, stage + " shooter remains enabled");
    }

    private static void near(double actual, double expected, String message) {
        check(Math.abs(actual - expected) < 1e-9, message);
    }

    private static void check(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }
}
