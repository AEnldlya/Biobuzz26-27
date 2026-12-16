package org.firstinspires.ftc.teamcode;

/**
 * Nonblocking mechanism schedule for Three Tip First: preload shot, first pickup, shot 2,
 * flower pickup, final shot. Drives advance on path completion, waits use strict > boundaries.
 */
final class ThreeTipFirstSequence {
    enum Stage {
        IDLE, SHOT1, DRIVE_PICKUP1, DRIVE_SHOT2, SHOT2,
        DRIVE_FLOWER, FLOWER, DRIVE_SHOT3, SHOT3, DONE
    }

    // Preload shot at the start pose (the export drives off at once; same timing as Two Tip Red).
    static final double FIRST_SHOT_WAIT_S = 3.0;
    static final double FIRST_SPINUP_S = 2.0;
    static final double FIRST_INTAKE_BEFORE_TRANSFER_S = 0.5;
    // Shots 2 and 3: intake first, then transfer feeds the shooter.
    static final double INTAKE_BEFORE_TRANSFER_S = 1.0;
    // No wait at the first pickup: it heads straight back to shoot once it arrives.
    // Shot 2: hold at (57, 7) for SHOT2_DELAY_S first, then shoot for SHOT2_SHOOT_S.
    static final double SHOT2_DELAY_S = 15.0;
    static final double SHOT2_SHOOT_S = 3.0;
    // Flower wait from the Turtle Tracer export.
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
                if (pathComplete) enter(Stage.DRIVE_SHOT2);
                break;
            case DRIVE_SHOT2:
                if (pathComplete) enter(Stage.SHOT2);
                break;
            case SHOT2:
                if (elapsedS() > SHOT2_DELAY_S + SHOT2_SHOOT_S) enter(Stage.DRIVE_FLOWER);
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
            case SHOT2:
                return elapsedS() >= SHOT2_DELAY_S;
            case DRIVE_PICKUP1:
            case DRIVE_FLOWER:
            case FLOWER:
            case SHOT3:
                return true;
            default:
                return false;
        }
    }

    boolean transferOn() {
        switch (stage) {
            case SHOT1:
                return elapsedS() >= FIRST_SPINUP_S + FIRST_INTAKE_BEFORE_TRANSFER_S;
            case SHOT2:
                return elapsedS() >= SHOT2_DELAY_S + INTAKE_BEFORE_TRANSFER_S;
            case SHOT3:
                return elapsedS() >= INTAKE_BEFORE_TRANSFER_S;
            default:
                return false;
        }
    }

    /** Down from the end of shot 2 until the final shot, which raises it (as Two Tip does). */
    boolean dropdownDown() {
        return stage == Stage.DRIVE_FLOWER || stage == Stage.FLOWER || stage == Stage.DRIVE_SHOT3;
    }

    boolean shooterOn() { return stage != Stage.IDLE && stage != Stage.DONE; }
}
