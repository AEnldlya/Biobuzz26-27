package org.firstinspires.ftc.teamcode;

/** Nonblocking mechanism schedule for the Turtle Tracer Two Tip Red Auto paths. */
final class TwoTipRedAutoSequence {
    enum Stage {
        IDLE, SHOT1, DRIVE_PICKUP1, PICKUP1, DRIVE_SHOT2, SHOT2, PARK, DONE
    }

    static final double FIRST_SHOT_WAIT_S = 4.5;
    static final double FIRST_SPINUP_S = 2.0;
    static final double INTAKE_BEFORE_TRANSFER_S = 1.0;
    static final double PICKUP1_WAIT_S = 1.0;
    static final double SHOT2_WAIT_S = 2.8;

    private Stage stage = Stage.IDLE;
    private double enteredS;
    private double nowS;

    void start(double now) {
        nowS = now;
        enter(Stage.SHOT1);
    }

    /** Arrival is used only by drive stages. Dwell clocks start at actual arrival. */
    void update(double now, boolean arrived) {
        nowS = now;
        switch (stage) {
            case SHOT1:
                if (elapsedS() >= FIRST_SHOT_WAIT_S) enter(Stage.DRIVE_PICKUP1);
                break;
            case DRIVE_PICKUP1:
                if (arrived) enter(Stage.PICKUP1);
                break;
            case PICKUP1:
                if (elapsedS() >= PICKUP1_WAIT_S) enter(Stage.DRIVE_SHOT2);
                break;
            case DRIVE_SHOT2:
                if (arrived) enter(Stage.SHOT2);
                break;
            case SHOT2:
                if (elapsedS() >= SHOT2_WAIT_S) enter(Stage.PARK);
                break;
            case PARK:
                if (arrived) enter(Stage.DONE);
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
                return true;
            default:
                return false;
        }
    }

    boolean transferOn() {
        if (stage == Stage.SHOT1) return elapsedS() >= FIRST_SPINUP_S + INTAKE_BEFORE_TRANSFER_S;
        return stage == Stage.SHOT2
                && elapsedS() >= INTAKE_BEFORE_TRANSFER_S;
    }

    boolean dropdownDown() {
        return stage == Stage.SHOT2;
    }

    boolean shooterOn() { return stage != Stage.IDLE && stage != Stage.DONE; }
}
