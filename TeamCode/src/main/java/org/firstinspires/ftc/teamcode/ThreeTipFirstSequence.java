package org.firstinspires.ftc.teamcode;

/**
 * Nonblocking mechanism schedule for Three Tip First: preload shot, first pickup, shot 2,
 * flower pickup, final shot. Drives advance on path completion, waits use strict > boundaries.
 */
final class ThreeTipFirstSequence {
    enum Stage {
        IDLE, SHOT1, DRIVE_PICKUP1, PICKUP1, DRIVE_SHOT2, SHOT2,
        DRIVE_FLOWER, FLOWER, DRIVE_SHOT3, SHOT3, DONE
    }

    // Preload shot at the start pose (the export drives off at once; same timing as Two Tip Red).
    static final double FIRST_SHOT_WAIT_S = 3.0;
    static final double FIRST_SPINUP_S = 2.0;
    static final double FIRST_INTAKE_BEFORE_TRANSFER_S = 0.5;
    // Shots 2 and 3: intake first, then transfer feeds the shooter.
    static final double INTAKE_BEFORE_TRANSFER_S = 1.0;
    // Waits from the Turtle Tracer export, except shot 2 (export 5 s, raised to 15 s on request;
    // the flower pickup and final shot then run into the 29-second cutoff).
    static final double PICKUP1_WAIT_S = 1.0;
    static final double SHOT2_WAIT_S = 15.0;
    static final double FLOWER_WAIT_S = 4.0;
    // Final shot at the end of backTooShoot (the export stops on arrival).
    static final double SHOT3_WAIT_S = 3.0;

    private Stage stage = Stage.IDLE;
    private double enteredS;
    private double nowS;

    void start(double now) {
        nowS = now;
        enter(Stage.SHOT1);
    }

    void update(double now, boolean pathComplete) {
        nowS = now;
        switch (stage) {
            case SHOT1:
                if (elapsedS() > FIRST_SHOT_WAIT_S) enter(Stage.DRIVE_PICKUP1);
                break;
            case DRIVE_PICKUP1:
                if (pathComplete) enter(Stage.PICKUP1);
                break;
            case PICKUP1:
                if (elapsedS() > PICKUP1_WAIT_S) enter(Stage.DRIVE_SHOT2);
                break;
            case DRIVE_SHOT2:
                if (pathComplete) enter(Stage.SHOT2);
                break;
            case SHOT2:
                if (elapsedS() > SHOT2_WAIT_S) enter(Stage.DRIVE_FLOWER);
                break;
            case DRIVE_FLOWER:
                if (pathComplete) enter(Stage.FLOWER);
                break;
            case FLOWER:
                if (elapsedS() > FLOWER_WAIT_S) enter(Stage.DRIVE_SHOT3);
                break;
            case DRIVE_SHOT3:
                if (pathComplete) enter(Stage.SHOT3);
                break;
            case SHOT3:
                if (elapsedS() > SHOT3_WAIT_S) enter(Stage.DONE);
                break;
            default:
                break;
        }
    }

    private void enter(Stage next) {
        stage = next;
        enteredS = nowS;
    }

    Stage stage() { return stage; }
    double elapsedS() { return nowS - enteredS; }

    boolean intakeOn() {
        switch (stage) {
            case SHOT1:
                return elapsedS() >= FIRST_SPINUP_S;
            case DRIVE_PICKUP1:
            case PICKUP1:
            case SHOT2:
            case DRIVE_FLOWER:
            case FLOWER:
            case SHOT3:
                return true;
            default:
                return false;
        }
    }

    boolean transferOn() {
        if (stage == Stage.SHOT1) return elapsedS() >= FIRST_SPINUP_S + FIRST_INTAKE_BEFORE_TRANSFER_S;
        return (stage == Stage.SHOT2 || stage == Stage.SHOT3)
                && elapsedS() >= INTAKE_BEFORE_TRANSFER_S;
    }

    /** Down from leaving shot 2 until the final shot, which raises it (as Two Tip does). */
    boolean dropdownDown() {
        return stage == Stage.DRIVE_FLOWER || stage == Stage.FLOWER || stage == Stage.DRIVE_SHOT3;
    }

    boolean shooterOn() { return stage != Stage.IDLE && stage != Stage.DONE; }
}
