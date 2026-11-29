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
 *   CASE 9  → shooting flower 1 balls (spin-up → feed → stop) → start flower-2 nav straight 1
 *   CASE 10 → flower-2 nav straight 1 → start turn right 90°
 *   CASE 11 → turning right 90° → start flower-2 nav straight 2
 *   CASE 12 → flower-2 nav straight 2 → start turn right 90°
 *   CASE 13 → turning right 90° → start creep into flower 2 (intake on)
 *   CASE 14 → creeping into flower 2 → dwell
 *   CASE 15 → dwelling → raise dropdown, stop intake, start drive back
 *   CASE 16 → driving back → start flower-2 shooter spin-up
 *   CASE 17 → shooting flower 2 balls (spin-up → feed → stop) → start park drive
 *   CASE 18 → driving to park → done
 *   CASE 19 → AUTO COMPLETE
 *
 * TO TUNE POSES: run "Red Auto Pose Finder" and paste the output into the POSES block below.
 * TO TUNE TIMING: change the constants in the TIMING block below.
 */
@Autonomous(name = "RED AUTO", group = "Biobuzz", preselectTeleOp = "TeleOp Scrimage")
public class RedAuto extends OpMode {

    // ===================================================================
    // POSES — set every pose using "Red Auto Pose Finder" and paste here.
    // All in FIELD coordinates (inches, degrees CCW from +X).
    // Field: (0,0) = red-wall + audience corner.
    //        +X = toward blue wall, +Y = toward far wall.
    //        Red start = (48, 7.5, 90°) — robot facing the far wall.
    // ===================================================================

    // After CASE 1: robot drove forward (stayed heading 90° = toward far wall)
    static final Pose AFTER_DRIVE1  = point(48,  32, 90);  // ← TUNE

    // After CASE 2: same position, turned right to face +X (blue wall)
    static final Pose AFTER_TURN1   = point(48,  32,  0);  // ← TUNE x/y to match AFTER_DRIVE1

    // After CASE 3: robot drove forward in +X direction
    static final Pose AFTER_DRIVE2  = point(72,  32,  0);  // ← TUNE

    // After CASE 4: same position, turned right to face -Y (audience wall)
    static final Pose AFTER_TURN2   = point(72,  32, 270); // ← TUNE x/y to match AFTER_DRIVE2

    // CASE 5→6: robot crept forward in -Y direction into flower 1
    static final Pose FLOWER1       = point(72,   9, 270); // ← TUNE to your flower 1 position

    // CASE 7→8: robot drove backward (+Y direction from 270° heading) to shoot
    static final Pose SHOT_POS1     = point(72, 120, 270); // ← TUNE (must be on red side, far wall area)

    // CASE 9→10: flower 2 nav — straight segment 1 from shot pos
    static final Pose F2_NAV1       = point(48, 120, 270); // ← TUNE

    // CASE 10→11: turn at F2_NAV1
    static final Pose F2_AFTER_TURN3 = point(48, 120,  0); // ← TUNE x/y to match F2_NAV1

    // CASE 11→12: flower 2 nav — straight segment 2
    static final Pose F2_NAV2       = point(48,  32,  0);  // ← TUNE

    // CASE 12→13: turn at F2_NAV2
    static final Pose F2_AFTER_TURN4 = point(48,  32, 270); // ← TUNE x/y to match F2_NAV2

    // CASE 13→14: robot crept into flower 2
    static final Pose FLOWER2       = point(48,   9, 270); // ← TUNE to your flower 2 position

    // CASE 15→16: robot drove backward after flower 2 to shoot
    static final Pose SHOT_POS2     = point(48, 120, 270); // ← TUNE

    // CASE 17→18: park position
    static final Pose PARK          = point(48, 108, 270); // ← TUNE (must be in red loading zone)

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
    private Path path_f2_nav1;      // flower-2 approach: straight segment 1
    private Path path_f2_turn3;     // flower-2 approach: turn 90°
    private Path path_f2_nav2;      // flower-2 approach: straight segment 2
    private Path path_f2_turn4;     // flower-2 approach: turn 90°
    private Path path_flower2;      // creep into flower 2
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
        follower.setPose(Field.RED_START);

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
            case 9: // SHOOT FLOWER 1 BALLS: spin up → feed → stop → start flower-2 nav 1
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S) {
                    transferMotor.setPower(TRANSFER_POWER);
                    intakeMotor.setPower(INTAKE_POWER);
                }
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S + COLLECTED_FEED_S) {
                    stopAll();
                    follower.follow(path_f2_nav1);
                    setStep(10);
                }
                break;

            // ---------------------------------------------------------------
            case 10: // TOWARD FLOWER 2 — straight 1: wait for arrival → start turn 90°
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    follower.follow(path_f2_turn3);
                    setStep(11);
                }
                break;

            // ---------------------------------------------------------------
            case 11: // TURN 90° (flower 2 nav): wait for turn done → straight 2
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    follower.follow(path_f2_nav2);
                    setStep(12);
                }
                break;

            // ---------------------------------------------------------------
            case 12: // TOWARD FLOWER 2 — straight 2: wait for arrival → start turn 90°
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    follower.follow(path_f2_turn4);
                    setStep(13);
                }
                break;

            // ---------------------------------------------------------------
            case 13: // TURN 90° (flower 2 nav): wait for turn done → lower dropdown, intake, creep in
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    dropdownServo.setPosition(DROPDOWN_DOWN);
                    intakeMotor.setPower(INTAKE_POWER);
                    follower.follow(path_flower2);
                    setStep(14);
                }
                break;

            // ---------------------------------------------------------------
            case 14: // CREEP INTO FLOWER 2: wait until at flower → start dwell timer
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    stepTimer.reset();
                    setStep(15);
                }
                break;

            // ---------------------------------------------------------------
            case 15: // DWELL at flower 2: wait → stop intake, raise dropdown, drive back
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= INTAKE_DWELL_S) {
                    intakeMotor.setPower(0);
                    dropdownServo.setPosition(DROPDOWN_UP);
                    follower.follow(path_cross2);
                    setStep(16);
                }
                break;

            // ---------------------------------------------------------------
            case 16: // DRIVE BACK after flower 2: wait for arrival → start shooter spin-up
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    shooterMotor.setPower(SHOOTER_POWER);
                    shooterMotor2.setPower(SHOOTER_POWER);
                    stepTimer.reset();
                    setStep(17);
                }
                break;

            // ---------------------------------------------------------------
            case 17: // SHOOT FLOWER 2 BALLS: spin up → feed → stop → start park drive
            // ---------------------------------------------------------------
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S) {
                    transferMotor.setPower(TRANSFER_POWER);
                    intakeMotor.setPower(INTAKE_POWER);
                }
                if (stepTimer.seconds() >= SHOOTER_SPINUP_S + COLLECTED_FEED_S) {
                    stopAll();
                    follower.follow(path_park);
                    setStep(18);
                }
                break;

            // ---------------------------------------------------------------
            case 18: // DRIVE TO PARK: wait for arrival → done
            // ---------------------------------------------------------------
                if (!follower.isBusy()) {
                    setStep(19);
                }
                break;

            // ---------------------------------------------------------------
            case 19: // DONE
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
        path_drive1    = line(Field.RED_START, AFTER_DRIVE1).constant(Field.RED_START.heading());
        path_turn1     = turnPath(AFTER_DRIVE1,   AFTER_TURN1);
        path_drive2    = line(AFTER_TURN1, AFTER_DRIVE2).constant(AFTER_TURN1.heading());
        path_turn2     = turnPath(AFTER_DRIVE2,   AFTER_TURN2);
        path_flower1   = line(AFTER_TURN2, FLOWER1).constant(AFTER_TURN2.heading());
        path_cross1    = line(FLOWER1, SHOT_POS1).constant(FLOWER1.heading());
        path_f2_nav1   = line(SHOT_POS1, F2_NAV1).constant(SHOT_POS1.heading());
        path_f2_turn3  = turnPath(F2_NAV1,        F2_AFTER_TURN3);
        path_f2_nav2   = line(F2_AFTER_TURN3, F2_NAV2).constant(F2_AFTER_TURN3.heading());
        path_f2_turn4  = turnPath(F2_NAV2,        F2_AFTER_TURN4);
        path_flower2   = line(F2_AFTER_TURN4, FLOWER2).constant(F2_AFTER_TURN4.heading());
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
        return line(from, turnEnd);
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
