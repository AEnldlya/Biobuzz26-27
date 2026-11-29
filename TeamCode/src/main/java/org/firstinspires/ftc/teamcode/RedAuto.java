package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED AUTO — Pedro Pathing pose-to-pose, switch/case sequencer.
 *
 * HOW TO READ:
 *   Each case either STARTS something (immediately advances to next case) or
 *   WAITS for the previous thing to finish (stays here until done, then advances).
 *
 *   CASE 0  → start preload shooter spin-up
 *   CASE 1  → shooting preload (spin-up → feed → stop) → start drive forward
 *   CASE 2  → driving forward → start turn right 90°
 *   CASE 3  → turning right 90° → start drive forward
 *   CASE 4  → driving forward → start turn right 90°
 *   CASE 5  → turning right 90° → start creep into flower 1 (intake on)
 *   CASE 6  → creeping into flower 1 → dwell so last balls fall in
 *   CASE 7  → dwelling → raise dropdown, stop intake, start drive backward across field
 *   CASE 8  → driving backward across field → start flower-1 shooter spin-up
 *   CASE 9  → shooting flower 1 balls (spin-up → feed → stop) → start 180° turn in place
 *   CASE 10 → turning 180° → lower dropdown, intake on, start straight drive into flower 2
 *   CASE 11 → driving into flower 2 → dwell
 *   CASE 12 → dwelling → raise dropdown, stop intake, start drive back
 *   CASE 13 → driving back → start flower-2 shooter spin-up
 *   CASE 14 → shooting flower 2 balls (spin-up → feed → stop) → start park drive
 *   CASE 15 → driving to park → done
 *   CASE 16 → AUTO COMPLETE
 *
 * TO TUNE POSES: run "Red Auto Pose Finder" and paste the output into the POSES block below.
 * TO TUNE TIMING: change the constants in the TIMING block below.
 */
@Autonomous(name = "RED AUTO", group = "Biobuzz", preselectTeleOp = "TeleOp Scrimage")
public class RedAuto extends OpMode {

    // ===================================================================
    // POSES — RELATIVE TO THE START. Record them with "Red Auto Pose Finder" and paste here.
    // Wherever the robot is placed is START = (0, 0, 0):
    //   +X = forward (the way the robot faced at the start), +Y = left,
    //   heading = degrees turned from the start heading (left/CCW positive).
    // The numbers below are placeholders: replace every one marked TUNE.
    // ===================================================================

    static final Pose START         = point(0, 0, 0);       // always (0, 0, 0)

    // After CASE 1: robot drove straight forward (heading unchanged)
    static final Pose AFTER_DRIVE1  = point(24,  0,   0);  // ← TUNE

    // After CASE 2: same spot, turned right 90°
    static final Pose AFTER_TURN1   = point(24,  0, 270);  // ← TUNE x/y to match AFTER_DRIVE1

    // After CASE 3: robot drove straight in the new direction
    static final Pose AFTER_DRIVE2  = point(24, -24, 270); // ← TUNE

    // After CASE 4: same spot, turned right 90° again
    static final Pose AFTER_TURN2   = point(24, -24, 180); // ← TUNE x/y to match AFTER_DRIVE2

    // CASE 5→6: robot crept straight into flower 1
    static final Pose FLOWER1       = point( 1, -24, 180); // ← TUNE to your flower 1 position

    // CASE 7→8: robot drove straight (backward) to the far shot position
    static final Pose SHOT_POS1     = point(110, -24, 180); // ← TUNE

    // CASE 9→10: turn 180° in place at SHOT_POS1 (calculated, nothing to tune)
    static final Pose F2_AFTER_TURN = new Pose(SHOT_POS1.x(), SHOT_POS1.y(),
            SHOT_POS1.heading() + Math.PI);

    // CASE 10→11: robot drove straight into flower 2 (keep its x/y in line with SHOT_POS1
    // and the heading equal to SHOT_POS1 + 180 so it is a straight drive)
    static final Pose FLOWER2       = point(124, -24,   0); // ← TUNE to your flower 2 position

    // CASE 12→13: robot drove straight (backward) after flower 2 to shoot
    static final Pose SHOT_POS2     = point(110, -24,   0); // ← TUNE

    // CASE 14→15: park position
    static final Pose PARK          = point(100, 28,    0); // ← TUNE (must be in red loading zone)

    // ===================================================================
    // TIMING CONSTANTS — all times in SECONDS
    // ===================================================================

    static final double SHOOTER_POWER     =  1.0;
    static final double INTAKE_POWER      = -0.66;
    static final double TRANSFER_POWER    =  1.0;
    static final double DROPDOWN_UP       =  0.0;
    static final double DROPDOWN_DOWN     =  0.83;

    static final double SHOOTER_SPINUP_S  = 2.0;  // time for shooter to reach full speed
    static final double PRELOAD_FEED_S    = 1.5;  // time to feed all 4 preload balls
    static final double COLLECTED_FEED_S  = 2.0;  // time to feed 4 collected balls
    static final double INTAKE_DWELL_S    = 0.5;  // dwell after stopping at flower

    // ===================================================================
    // HARDWARE
    // ===================================================================

    private Follower follower;
    private Hubs     hubs;

    private DcMotor   intakeMotor;
    private DcMotor   transferMotor;
    private DcMotorEx shooterMotor;
    private DcMotorEx shooterMotor2;
    private Servo     dropdownServo;

    // ===================================================================
    // PATHS — one per movement step, built in buildPaths()
    // ===================================================================

    private Path path_drive1;       // forward from start
    private Path path_turn1;        // right 90° in place
    private Path path_drive2;       // forward in new direction
    private Path path_turn2;        // right 90° in place
    private Path path_flower1;      // creep into flower 1
    private Path path_cross1;       // backward across field to shot pos 1
    private Path path_f2_turn;      // turn 180° in place at the far shot position
    private Path path_flower2;      // straight drive into flower 2
    private Path path_cross2;       // drive back after flower 2
    private Path path_park;         // drive to park

    // ===================================================================
    // STATE
    // ===================================================================

    private int   step = 0;
    private final Timer stepTimer = new Timer();

    // ===================================================================
    // LIFECYCLE
    // ===================================================================

    @Override
    public void init() {
        hubs = new Hubs(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true); // Pedro 3: replaces followPath(path, true) "hold end"
        // Wherever the robot is placed is the start: (0, 0, 0), like the Pose Finder.
        follower.setPose(START);

        intakeMotor   = hardwareMap.get(DcMotor.class,   "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class,   "transferMotor");
        shooterMotor  = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "shooterMotor2");
        dropdownServo = hardwareMap.get(Servo.class,     "dropdownServo");

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        stopAll();
        dropdownServo.setPosition(DROPDOWN_UP);

        buildPaths();

        telemetry.addLine("RED AUTO ready — waiting for START");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        hubs.clearCache();
        follower.update();
    }

    @Override
    public void start() {
        setStep(0);
    }

    @Override
    public void loop() {
        hubs.clearCache();
        follower.update();

        pathSequence();

        telemetry.addData("step", step);
        telemetry.addData("busy", follower.isBusy());
        telemetry.addData("pose", "x %.1f  y %.1f  h %.0f°",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
        follower.drivetrain.stop();
        stopAll();
    }

    // ===================================================================
    // PATH SEQUENCE
    // Each case either:
    //   - starts an action and immediately advances step, OR
    //   - waits for a condition, then starts the NEXT action and advances.
    // ===================================================================

    private void pathSequence() {
        switch (step) {

            // ---------------------------------------------------------------
            case 0: // → start shooter spin-up for preload
            // ---------------------------------------------------------------
                shooterMotor.setPower(SHOOTER_POWER);
                shooterMotor2.setPower(SHOOTER_POWER);
                stepTimer.reset();
                setStep(1);
                break;

            // ---------------------------------------------------------------
            case 1: // SHOOT PRELOAD: spin up → feed → stop → start drive forward
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S) {
                    // shooter is at speed — start feeding
                    transferMotor.setPower(TRANSFER_POWER);
                    intakeMotor.setPower(INTAKE_POWER);
                }
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S + PRELOAD_FEED_S) {
                    stopAll();
                    follower.follow(path_drive1);
                    setStep(2);
                }
                break;

            // ---------------------------------------------------------------
            case 2: // DRIVE FORWARD: wait for arrival → start turn right 90°
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    follower.follow(path_turn1);
                    setStep(3);
                }
                break;

            // ---------------------------------------------------------------
            case 3: // TURN RIGHT 90°: wait for turn done → start drive forward
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    follower.follow(path_drive2);
                    setStep(4);
                }
                break;

            // ---------------------------------------------------------------
            case 4: // DRIVE FORWARD: wait for arrival → start turn right 90°
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    follower.follow(path_turn2);
                    setStep(5);
                }
                break;

            // ---------------------------------------------------------------
            case 5: // TURN RIGHT 90°: wait for turn done → lower dropdown, intake, creep in
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    dropdownServo.setPosition(DROPDOWN_DOWN);
                    intakeMotor.setPower(INTAKE_POWER);
                    follower.follow(path_flower1);
                    setStep(6);
                }
                break;

            // ---------------------------------------------------------------
            case 6: // CREEP INTO FLOWER 1: wait until at flower → start dwell timer
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    stepTimer.reset();
                    setStep(7);
                }
                break;

            // ---------------------------------------------------------------
            case 7: // DWELL at flower 1: wait → stop intake, raise dropdown, cross field
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= INTAKE_DWELL_S) {
                    intakeMotor.setPower(0);
                    dropdownServo.setPosition(DROPDOWN_UP);
                    follower.follow(path_cross1);
                    setStep(8);
                }
                break;

            // ---------------------------------------------------------------
            case 8: // DRIVE BACKWARD ACROSS FIELD: wait for arrival → start shooter spin-up
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    shooterMotor.setPower(SHOOTER_POWER);
                    shooterMotor2.setPower(SHOOTER_POWER);
                    stepTimer.reset();
                    setStep(9);
                }
                break;

            // ---------------------------------------------------------------
            case 9: // SHOOT FLOWER 1 BALLS: spin up → feed → stop → start 180° turn in place
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S) {
                    transferMotor.setPower(TRANSFER_POWER);
                    intakeMotor.setPower(INTAKE_POWER);
                }
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S + COLLECTED_FEED_S) {
                    stopAll();
                    follower.follow(path_f2_turn);
                    setStep(10);
                }
                break;

            // ---------------------------------------------------------------
            case 10: // TURN 180°: wait for turn done → lower dropdown, intake, drive into flower 2
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    dropdownServo.setPosition(DROPDOWN_DOWN);
                    intakeMotor.setPower(INTAKE_POWER);
                    follower.follow(path_flower2);
                    setStep(11);
                }
                break;

            // ---------------------------------------------------------------
            case 11: // DRIVE INTO FLOWER 2: wait until at flower → start dwell timer
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    stepTimer.reset();
                    setStep(12);
                }
                break;

            // ---------------------------------------------------------------
            case 12: // DWELL at flower 2: wait → stop intake, raise dropdown, drive back
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= INTAKE_DWELL_S) {
                    intakeMotor.setPower(0);
                    dropdownServo.setPosition(DROPDOWN_UP);
                    follower.follow(path_cross2);
                    setStep(13);
                }
                break;

            // ---------------------------------------------------------------
            case 13: // DRIVE BACK after flower 2: wait for arrival → start shooter spin-up
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    shooterMotor.setPower(SHOOTER_POWER);
                    shooterMotor2.setPower(SHOOTER_POWER);
                    stepTimer.reset();
                    setStep(14);
                }
                break;

            // ---------------------------------------------------------------
            case 14: // SHOOT FLOWER 2 BALLS: spin up → feed → stop → start park drive
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S) {
                    transferMotor.setPower(TRANSFER_POWER);
                    intakeMotor.setPower(INTAKE_POWER);
                }
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S + COLLECTED_FEED_S) {
                    stopAll();
                    follower.follow(path_park);
                    setStep(15);
                }
                break;

            // ---------------------------------------------------------------
            case 15: // DRIVE TO PARK: wait for arrival → done
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    setStep(16);
                }
                break;

            // ---------------------------------------------------------------
            case 16: // DONE
            // ---------------------------------------------------------------
                telemetry.addLine("AUTO COMPLETE");
                break;
        }
    }

    // ===================================================================
    // BUILD PATHS
    //
    // Straight paths use .constant() so the robot does NOT rotate while moving.
    // Turn paths are a tiny move (0.5 in) in the new heading direction —
    //   this gives Pedro a valid non-zero path and acts as a point turn.
    // ===================================================================

    private void buildPaths() {
        path_drive1    = line(START, AFTER_DRIVE1).constant(START.heading());
        path_turn1     = turnPath(AFTER_DRIVE1,   AFTER_TURN1);
        path_drive2    = line(AFTER_TURN1, AFTER_DRIVE2).constant(AFTER_TURN1.heading());
        path_turn2     = turnPath(AFTER_DRIVE2,   AFTER_TURN2);
        path_flower1   = line(AFTER_TURN2, FLOWER1).constant(AFTER_TURN2.heading());
        path_cross1    = line(FLOWER1, SHOT_POS1).constant(FLOWER1.heading());
        path_f2_turn   = turnPath(SHOT_POS1,      F2_AFTER_TURN);
        path_flower2   = line(F2_AFTER_TURN, FLOWER2).constant(F2_AFTER_TURN.heading());
        path_cross2    = line(FLOWER2, SHOT_POS2).constant(FLOWER2.heading());
        path_park      = line(SHOT_POS2, PARK).constant(SHOT_POS2.heading());
    }

    // ===================================================================
    // HELPERS
    // ===================================================================

    /** Convenience: build a Pose from x, y, heading-in-degrees. */
    private static Pose point(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /**
     * Point turn: creates a tiny (0.5-inch) path in the new heading direction.
     * This gives Pedro a valid non-zero path while acting as a rotation in place.
     * Pedro's heading controller does the rotation; the tiny translation is negligible.
     */
    private static Path turnPath(Pose from, Pose to) {
        double h = to.heading();
        Pose turnEnd = new Pose(
                from.x() + 0.5 * Math.cos(h),
                from.y() + 0.5 * Math.sin(h),
                h);
        // Explicitly target the new heading: Pedro turns to it and holds (holdEnd) until the
        // heading is within its end tolerance, so isBusy() stays true until the turn is done.
        return line(from, turnEnd).constant(h);
    }

    /** Stop all motors (drivetrain NOT included — Pedro controls that). */
    private void stopAll() {
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
        shooterMotor.setPower(0);
        shooterMotor2.setPower(0);
    }

    private void setStep(int s) {
        step = s;
    }
}
