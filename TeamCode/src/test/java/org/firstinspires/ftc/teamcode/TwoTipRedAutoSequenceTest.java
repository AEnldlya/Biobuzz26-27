package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.TwoTipRedAutoSequence.Stage.*;

/** Virtual-clock test of the entire auto, including exact feed boundaries and path arrivals. */
public final class TwoTipRedAutoSequenceTest {
    private static int checks;

    public static void main(String[] args) {
        verifySequence(true); // newest red export
        verifySequence(false); // unchanged blue sequence
        System.out.println("TwoTipRedAutoSequence: " + checks + " checks passed");
    }

    private static void verifySequence(boolean chained) {
        TwoTipRedAutoSequence s = new TwoTipRedAutoSequence(chained);
        expect(s, IDLE, false, false, false, false);
        s.start(0);
        expect(s, SHOT1, false, false, false, true);
        s.update(1.999, true);
        expect(s, SHOT1, false, false, false, true);
        s.update(2, false);
        expect(s, SHOT1, true, false, false, true);
        s.update(2.499, false);
        expect(s, SHOT1, true, false, false, true);
        s.update(2.5, false);
        expect(s, SHOT1, true, true, false, true);
        s.update(3, true);
        expect(s, SHOT1, true, true, false, true);
        s.update(3.001, true);
        expect(s, DRIVE_PICKUP1_APPROACH, true, false, false, true);
        s.update(4, false);
        expect(s, DRIVE_PICKUP1_APPROACH, true, false, false, true);
        if (!chained) {
            s.update(4, true);
            expect(s, DRIVE_PICKUP1, true, false, false, true);
        }
        s.update(5, true);
        expect(s, PICKUP1, true, false, false, true);
        s.update(6, true);
        expect(s, PICKUP1, true, false, false, true);
        s.update(6.001, false);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        s.update(7, false);
        expect(s, DRIVE_SHOT2, false, false, false, true);
        s.update(8, true);
        expect(s, SHOT2, true, false, true, true);
        near(s.elapsedS(), 0, "shot 2 dwell starts after follower completion");
        s.update(8.999, true);
        expect(s, SHOT2, true, false, true, true);
        s.update(9, false);
        expect(s, SHOT2, true, true, true, true);
        s.update(10, true);
        expect(s, SHOT2, true, true, true, true);
        s.update(10.001, false);
        expect(s, DRIVE_PICKUP2, true, false, true, true);
        s.update(11, false);
        expect(s, DRIVE_PICKUP2, true, false, true, true);
        s.update(12, true);
        expect(s, PICKUP2, true, false, true, true);
        near(s.elapsedS(), 0, "second pickup receives its own dwell");
        s.update(14, true);
        expect(s, PICKUP2, true, false, true, true);
        s.update(14.001, false);
        expect(s, DRIVE_SHOT3, false, false, true, true);
        s.update(15, false);
        expect(s, DRIVE_SHOT3, false, false, true, true);
        s.update(16, true);
        expect(s, SHOT3, true, false, false, true);
        s.update(16.999, true);
        expect(s, SHOT3, true, false, false, true);
        s.update(17, false);
        expect(s, SHOT3, true, true, false, true);
        s.update(18, true);
        expect(s, SHOT3, true, true, false, true);
        s.update(18.001, false);
        expect(s, PARK, false, false, false, true);
        s.update(19, false);
        expect(s, PARK, false, false, false, true);
        s.update(20, true);
        expect(s, DONE, false, false, false, false);
        s.update(40, true);
        expect(s, DONE, false, false, false, false);

        // Delayed loops cannot skip line2 or start a pickup's dwell before its path completes.
        TwoTipRedAutoSequence delayed = new TwoTipRedAutoSequence(chained);
        delayed.start(0);
        delayed.update(5.5, false);
        expect(delayed, DRIVE_PICKUP1_APPROACH, true, false, false, true);
        delayed.update(20, false);
        expect(delayed, DRIVE_PICKUP1_APPROACH, true, false, false, true);
        if (!chained) {
            delayed.update(21, true);
            expect(delayed, DRIVE_PICKUP1, true, false, false, true);
        }
        delayed.update(22, true);
        expect(delayed, PICKUP1, true, false, false, true);
        near(delayed.elapsedS(), 0, "late pickup receives its entire dwell");
        delayed.update(23, true);
        expect(delayed, PICKUP1, true, false, false, true);
        delayed.update(23.001, false);
        expect(delayed, DRIVE_SHOT2, false, false, false, true);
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
