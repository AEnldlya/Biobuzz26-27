package org.firstinspires.ftc.teamcode;

/** Nonblocking mechanism schedule for the Turtle Tracer Two Tip Red Auto paths. */
final class TwoTipRedAutoSequence {
    enum Stage {
        IDLE, SHOT1, DRIVE_PICKUP1_APPROACH, DRIVE_PICKUP1, PICKUP1, DRIVE_SHOT2,
        SHOT2, DRIVE_PICKUP2, PICKUP2, DRIVE_SHOT3, SHOT3, PARK, DONE
    }

    static final double FIRST_SHOT_WAIT_S = 3.0;
    static final double FIRST_SPINUP_S = 2.0;
    // Fit preload feeding inside the export's 3-second dwell without extending its route.
    static final double FIRST_INTAKE_BEFORE_TRANSFER_S = 0.5;
    static final double INTAKE_BEFORE_TRANSFER_S = 1.0;
    static final double PICKUP1_WAIT_S = 1.0;
    static final double SHOT2_WAIT_S = 2.0;
    static final double PICKUP2_WAIT_S = 2.0;
    static final double SHOT3_WAIT_S = 2.0;

    private Stage stage = Stage.IDLE;
    private double enteredS;
    private double nowS;
    private final boolean chainedFirstPickup;

    TwoTipRedAutoSequence() { this(true); }

    /** Only red adopts the newly chained pickup; blue keeps its separate line2 transition. */
    TwoTipRedAutoSequence(boolean chainedFirstPickup) {
        this.chainedFirstPickup = chainedFirstPickup;
    }

    void start(double now) {
        nowS = now;
        enter(Stage.SHOT1);
    }

    /** Match the export: drives advance on !follower.isBusy(), waits use strict > boundaries. */
    void update(double now, boolean pathComplete) {
        nowS = now;
        switch (stage) {
            case SHOT1:
                if (elapsedS() > FIRST_SHOT_WAIT_S) enter(Stage.DRIVE_PICKUP1_APPROACH);
                break;
            case DRIVE_PICKUP1_APPROACH:
                if (pathComplete) enter(chainedFirstPickup ? Stage.PICKUP1 : Stage.DRIVE_PICKUP1);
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
                if (elapsedS() > SHOT2_WAIT_S) enter(Stage.DRIVE_PICKUP2);
                break;
            case DRIVE_PICKUP2:
                if (pathComplete) enter(Stage.PICKUP2);
                break;
            case PICKUP2:
                if (elapsedS() > PICKUP2_WAIT_S) enter(Stage.DRIVE_SHOT3);
                break;
            case DRIVE_SHOT3:
                if (pathComplete) enter(Stage.SHOT3);
                break;
            case SHOT3:
                if (elapsedS() > SHOT3_WAIT_S) enter(Stage.PARK);
                break;
            case PARK:
                if (pathComplete) enter(Stage.DONE);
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
            case DRIVE_PICKUP1_APPROACH:
            case DRIVE_PICKUP1:
            case PICKUP1:
            case SHOT2:
            case DRIVE_PICKUP2:
            case PICKUP2:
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

    boolean dropdownDown() {
        return stage == Stage.SHOT2 || stage == Stage.DRIVE_PICKUP2 || stage == Stage.PICKUP2
                || stage == Stage.DRIVE_SHOT3;
    }

    boolean shooterOn() { return stage != Stage.IDLE && stage != Stage.DONE; }
}
