package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED AUTO — start-relative, step-by-step.
 *
 * THE PATH (one line per step in buildSteps()):
 *   1. Shoot the 4 preloads where the robot starts.
 *   2. Drive straight forward with the intake on, picking balls up off the field -> PICKUP1.
 *   3. Drive back to the start (0, 0, 0), no shot and no stop (moves on within 3 in). The intake
 *      keeps running PICKUP1_LEAVE_INTAKE_S into this drive so the last balls get pulled in.
 *   4. Strafe right -> STRAFE1.
 *   5. Turn 90, drive straight across the field with the intake on -> CROSS1. Turn to heading
 *      CROSS1_SHOT_HEADING_DEG (0) and shoot there.
 *   6. Turn 90, drive straight -> NAV1.
 *   7. Turn 90, drive straight into flower 1 with the intake on -> FLOWER1. Shoot right there.
 *   8. Drive backwards -> BACK1.
 *   9. Turn 90 left, drive straight -> NAV2.  Turn 90 left, drive straight -> NAV3.
 *  10. Turn 90 right, drive straight into flower 2 with the intake on -> FLOWER2.
 *  11. Drive that path in reverse (back to NAV3, NAV2, BACK1), then to END_POSE near flower 1,
 *      and shoot (SHOOT_AT_END).
 *
 * TURNS ARE AUTOMATIC: each drive step first turns in place to its pose's heading if the robot
 * is not already facing that way, then drives straight holding that heading. So every pose's
 * heading is simply the heading the robot drives that leg with - exactly what the Pose Finder
 * records at the end of the leg.
 *
 * TURRET + SHOOTER are TeleOp Scrimage's: ServoTurret tracking the closest red CELL, and the
 * TeleOpShotRegression RPM/hood (ScrimageShooter). Both need the robot's FIELD position, so the
 * start-relative pose is converted through Field.RED_START = TeleOp's start (57, 7, 180).
 * Start the robot on TeleOp's start spot for the tracking to be right.
 *
 * SHOT HEADINGS: a shot with its own heading (CROSS1) turns to it first. Any other shot where the
 * goal is past the turret's +/-156 deg travel (more than SHOT_MAX_TURRET_DEG around) turns in
 * place just enough to bring it within reach (FLOWER1: ~20 deg right). Each shot then waits (up
 * to AIM_MAX_S) for the robot to be on its shot heading and the turret settled on the goal.
 */
@Autonomous(name = "RED AUTO", group = "Biobuzz", preselectTeleOp = "Red Scrimage TeleOp")
public class RedAuto extends OpMode {

    // ===================================================================
    // POSES — RELATIVE TO THE START. Record them with "Red Auto Pose Finder" and paste here.
    // Wherever the robot is placed is START = (0, 0, 0):
    //   +X = forward (the way the robot faced at the start), +Y = left,
    //   heading = degrees turned from the start heading (left/CCW positive).
    // Every UNSET pose must be filled in: the auto will not run until they all are.
    // ===================================================================

    private static final double UNSET = Double.NaN;
    static final Pose START    = point(0, 0, 0);                 // always (0, 0, 0)

    static final Pose PICKUP1  = point(47, 0, 2); // straight forward, ground balls
    static final Pose STRAFE1  = point(-4, -11.4, -90); // strafed right from the start
    static final Pose CROSS1   = point(-5.5, -110, -90); // turn 90, straight across the field
    static final Pose NAV1     = point(10, -100, 0); // turn 90, straight
    static final Pose FLOWER1  = point(10, -114, -90); // turn 90, straight INTO flower 1
    static final Pose BACK1    = point(20, -100, 90); // backed straight out of flower 1
    static final Pose NAV2     = point(20, -105, 0); // turn 90 LEFT, straight
    static final Pose NAV3     = point(20, -80, -90); // turn 90 LEFT, straight
    static final Pose FLOWER2  = point(47, -70, 0); // turn 90 RIGHT, straight INTO flower 2
    static final Pose END_POSE = point(0, -100, 0); // near flower 1, after the reverse path

    // The CROSS1 shot (2nd shot): turn to this heading first, then shoot. 0 = facing the way the
    // robot faced at the start, which is also NAV1's heading, so the next drive needs no turn.
    static final double CROSS1_SHOT_HEADING_DEG = 0.0;

    // Shoot the flower-2 balls at END_POSE (the path description ends there; set false to skip).
    static final boolean SHOOT_AT_END = true;

    // ===================================================================
    // TIMING / POWERS
    // ===================================================================

    static final double INTAKE_POWER      = -0.66; // same as TeleOp Scrimage
    static final double TRANSFER_POWER    =  1.0;  // same as TeleOp Scrimage A button
    static final double DROPDOWN_UP       =  0.0;  // TeleOp LB
    static final double DROPDOWN_DOWN     =  0.83; // TeleOp RB
    static final double DROPDOWN_TRAVEL_S =  0.8;  // full sweep time, same as TeleOp

    static final double SPINUP_MAX_S      = 2.0;  // longest wait for the flywheels before feeding
    static final double AIM_MAX_S         = 3.0;  // longest wait for the turret to settle on the goal
    static final double PRELOAD_FEED_S    = 1.5;  // feed time for the 4 preloads
    static final double COLLECTED_FEED_S  = 2.0;  // feed time for 4 collected balls
    static final double INTAKE_DWELL_S    = 1.0;  // intake keeps running after a pickup drive
    // After the first pickup the intake keeps running this long while the robot drives away.
    static final double PICKUP1_LEAVE_INTAKE_S = 4.0;
    // Pickup/flower approach drives are capped at 40% of top speed (~22 in/s).
    static final double INTAKE_SPEED_FRACTION = 0.4;
    static final double CREEP_SPEED       = 12.0; // in/s for the final creep into a FLOWER
    // Flower pickups creep straight ahead up to this far, slowly, until pressed on the FLOWER.
    static final double FLOWER_CREEP_IN       = 12.0;
    static final double FLOWER_CREEP_TIMEOUT_S = 2.0;
    static final double STALL_SPEED   = 2.0;  // in/s: slower than this counts as stopped
    static final double STALL_IGNORE_S = 0.3; // ignore "stopped" while the creep is starting
    static final double STALL_TIME_S  = 0.25; // stopped this long = pressed against the FLOWER
    static final double DRIVE_TIMEOUT_S   = 6.0;  // give up on a drive/turn and carry on
    // "Pass-through" drives move on once this close, instead of stopping and settling on the point.
    static final double PASS_THROUGH_IN   = 3.0;
    // A turn in place counts as done within this many degrees, or after TURN_TIMEOUT_S.
    static final double TURN_DONE_DEG     = 4.0;
    static final double TURN_TIMEOUT_S    = 2.0;
    // EVERY drive in the auto runs at half of top speed (~27 in/s) for consistency.
    static final double DRIVE_SPEED_FRACTION = 0.5;
    static final double TURN_THRESHOLD_DEG = 5.0; // turn in place first if off by more than this
    // Before a shot, turn in place so the goal is no more than this far from straight ahead
    // (turret limit is 156 deg; the margin covers odometry drift).
    static final double SHOT_MAX_TURRET_DEG = 140.0;
    // A shot feeds only once the robot is within this of its shot heading (or after AIM_MAX_S).
    static final double SHOT_HEADING_TOL_DEG = 3.0;

    // ===================================================================
    // STEPS
    // ===================================================================

    private enum Kind { SHOOT, DRIVE, INTAKE_DRIVE }

    private static final class Step {
        final String name;
        final Kind kind;
        final Pose target;      // DRIVE / INTAKE_DRIVE
        final double feedS;     // SHOOT
        final boolean dwell;    // INTAKE_DRIVE: keep intaking INTAKE_DWELL_S after arriving
        final boolean passThrough; // DRIVE: move on within PASS_THROUGH_IN, no stop/settle
        boolean slow;           // INTAKE_DRIVE: capped at INTAKE_SPEED_FRACTION of top speed
        boolean creep;          // INTAKE_DRIVE: creep into the FLOWER after arriving
        double leaveIntakeS;    // INTAKE_DRIVE: intake keeps running this long into the next step
        double shotHeading = Double.NaN; // SHOOT: turn to this heading (rad) first; NaN = none

        Step(String name, Kind kind, Pose target, double feedS, boolean dwell, boolean passThrough) {
            this.name = name;
            this.kind = kind;
            this.target = target;
            this.feedS = feedS;
            this.dwell = dwell;
            this.passThrough = passThrough;
        }
    }

    private Step[] steps;

    private void buildSteps() {
        steps = new Step[] {
                shoot("Shoot preloads", PRELOAD_FEED_S),
                leaveIntake(pickup("Drive forward, pick up off the field", PICKUP1), PICKUP1_LEAVE_INTAKE_S),
                driveThrough("Back to the start (no stop)", START),
                drive("Strafe right", STRAFE1),
                intakeDrive("Turn 90, across the field, intake on", CROSS1),
                shootFacing("Shoot ground balls at CROSS1", COLLECTED_FEED_S, CROSS1_SHOT_HEADING_DEG),
                drive("Turn 90, drive", NAV1),
                flowerPickup("Turn 90, into flower 1", FLOWER1),
                shoot("Shoot at flower 1", COLLECTED_FEED_S),
                drive("Back out of flower 1", BACK1),
                drive("Turn left 90, drive", NAV2),
                drive("Turn left 90, drive", NAV3),
                flowerPickup("Turn right 90, into flower 2", FLOWER2),
                // Reverse the path: back out along each leg with that leg's heading.
                drive("Reverse to NAV3", at(NAV3, FLOWER2)),
                drive("Reverse to NAV2", at(NAV2, NAV3)),
                drive("Reverse to BACK1", at(BACK1, NAV2)),
                drive("To END_POSE near flower 1", END_POSE),
                SHOOT_AT_END ? shoot("Shoot flower 2 balls", COLLECTED_FEED_S) : null,
        };
        steps = java.util.Arrays.stream(steps).filter(s -> s != null).toArray(Step[]::new);
    }

    // ===================================================================
    // HARDWARE + STATE
    // ===================================================================

    private Follower follower;
    private Hubs hubs;
    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private Servo dropdownServo;
    private ServoTurret turret;
    private Field.CellSide cell;    // goal CELL, kept between loops
    private ScrimageShooter shooter;

    private int stepIndex = 0;
    private boolean turning;        // DRIVE steps: currently in the turn-in-place phase
    private boolean dwelling;       // INTAKE_DRIVE: path done, intake still running
    private boolean creeping;       // flower pickup: creeping in until pressed on the FLOWER
    private double stalledSinceS = -1;
    private boolean feeding;        // SHOOT: feed started
    private boolean aiming;         // SHOOT: turning to the shot heading
    private double aimHeading;      // SHOOT: heading the robot shoots at
    private double intakeTailEndS = -1; // autoTimer time the leftover intake run stops; -1 = none
    private boolean done;
    private final Timer stepTimer = new Timer();
    private final Timer phaseTimer = new Timer();
    private final Timer autoTimer = new Timer();   // seconds since START (AUTO is 30 s)
    private String problem;

    private double dropdownTarget = Double.NaN;
    private double dropdownCommand = DROPDOWN_UP; // starts UP (starting configuration)
    private long dropdownLastNs;

    // ===================================================================
    // LIFECYCLE
    // ===================================================================

    @Override
    public void init() {
        buildSteps();
        problem = missingPose();
        if (problem != null) {
            telemetry.addLine("WILL NOT RUN - " + problem);
            telemetry.addLine("Record it with 'Red Auto Pose Finder' and paste it into RedAuto.");
            telemetry.update();
            return;
        }
        FtcDashboard.getInstance(); // registers the dashboard web page for live Pedro tuning
        hubs = new Hubs(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true);
        // Wherever the robot is placed is the start: (0, 0, 0), like the Pose Finder.
        follower.setPose(START);

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        dropdownServo = hardwareMap.get(Servo.class, "dropdownServo");
        shooter = new ScrimageShooter(hardwareMap);
        turret = new ServoTurret(hardwareMap); // centers at 0.5 like TeleOp
        feedOff();
        liftDropdown(); // flower dropdown starts UP, like TeleOp Scrimage

        telemetry.addLine("RED AUTO ready. Robot on TeleOp's start spot (57, 7) facing the red wall.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (problem != null) return;
        hubs.clearCache();
        follower.update();
    }

    @Override
    public void start() {
        if (problem != null) return;
        autoTimer.reset();
        liftDropdown(); // make sure the flower dropdown is UP as the auto begins
        shooter.setEnabled(true);
        enterStep();
    }

    @Override
    public void loop() {
        if (problem != null) {
            telemetry.addLine("WILL NOT RUN - " + problem);
            telemetry.update();
            return;
        }
        Constants.applyTuning(); // apply live dashboard tuning changes
        if (autoTimer.seconds() >= 29.0) {
            stop();
            requestOpModeStop();
            return;
        }
        hubs.clearCache();
        follower.update();

        // TeleOp tracking: closest red CELL from the robot's FIELD position.
        Pose field = Field.redStartToField(follower.pose());
        cell = RedGoalDistance.closestRedCell(field, cell); // hysteresis: no flip-flop at midline
        Pose goal = Field.cellAimPoint(Alliance.RED, cell);
        turret.update(field, goal, false);
        shooter.update(field, goal, cell);

        if (!done) updateStep();
        if (intakeTailEndS >= 0 && autoTimer.seconds() >= intakeTailEndS) {
            intakeTailEndS = -1;
            if (!intakeWanted()) intakeMotor.setPower(0);
        }
        moveDropdown();

        telemetry.addData("AUTO time", "%.1f s of 30", autoTimer.seconds());
        telemetry.addData("Step", done ? "DONE" : (stepIndex + 1) + "/" + steps.length + " "
                + steps[stepIndex].name + (turning ? " (turning)" : aiming ? " (turning to shot heading)"
                : creeping ? " (creeping into flower)" : dwelling ? " (intake dwell)" : ""));
        Pose p = follower.pose();
        telemetry.addData("Pose from start", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Field pose", "x %.1f  y %.1f  h %.0f  -> %s CELL",
                field.x(), field.y(), Math.toDegrees(field.heading()), cell);
        turret.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        feedOff();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.center();
    }

    // ===================================================================
    // STEP LOGIC
    // ===================================================================

    private void enterStep() {
        Step step = steps[stepIndex];
        stepTimer.reset();
        phaseTimer.reset();
        turning = false;
        dwelling = false;
        creeping = false;
        feeding = false;
        aiming = false;
        transferMotor.setPower(0);
        if (intakeTailEndS < 0) intakeMotor.setPower(0); // else: leftover run from the last pickup
        Pose from = follower.pose();
        switch (step.kind) {
            case SHOOT: {
                // The step's own shot heading, else turn only if the goal is past the turret's
                // travel (just enough for it to aim; 0 when it can already reach).
                aimHeading = !Double.isNaN(step.shotHeading) ? step.shotHeading
                        : from.heading() + Math.toRadians(shotTurnDeg());
                if (Math.abs(angleDiffDeg(aimHeading, from.heading())) > TURN_THRESHOLD_DEG) {
                    aiming = true;
                    follower.follow(turnPath(from, aimHeading));
                } else {
                    // Shoot right where the robot is; the hold squares up the last few degrees.
                    follower.hold(new Pose(from.x(), from.y(), aimHeading));
                }
                break;
            }
            case INTAKE_DRIVE:
                dropdownTarget = DROPDOWN_DOWN;
                intakeMotor.setPower(INTAKE_POWER);
                // fall through: turn first if needed, then drive
            case DRIVE:
                if (Math.abs(angleDiffDeg(step.target.heading(), from.heading())) > TURN_THRESHOLD_DEG) {
                    turning = true;
                    follower.follow(turnPath(from, step.target.heading()));
                } else {
                    startDrive(step, from);
                }
                break;
        }
    }

    private void startDrive(Step step, Pose from) {
        follower.follow(withSpeedCap(line(from, step.target).constant(step.target.heading()),
                step.slow));
        phaseTimer.reset();
    }

    /**
     * Every drive runs at DRIVE_SPEED_FRACTION of top speed; pickup approaches at
     * INTAKE_SPEED_FRACTION; extraCap (e.g. the flower creep) limits it further.
     * The lowest cap wins.
     */
    private Path withSpeedCap(Path path, boolean slow, double extraCap) {
        double cap = Math.min(extraCap, DRIVE_SPEED_FRACTION * Constants.maxForwardVelocity);
        if (slow) cap = Math.min(cap, INTAKE_SPEED_FRACTION * Constants.maxForwardVelocity);
        return Double.isInfinite(cap) ? path
                : path.with(Constants.foresightConfig.maxVelocityConstraint.at(cap));
    }

    private Path withSpeedCap(Path path, boolean slow) {
        return withSpeedCap(path, slow, Double.POSITIVE_INFINITY);
    }

    /**
     * Flower pickups: after reaching the flower pose, creep straight ahead (the way the robot
     * faces) with the intake on until it is pressed against the FLOWER, so the pickup still
     * works if the recorded pose stops a few inches short.
     */
    private void startCreep() {
        Pose from = follower.pose();
        Pose ahead = new Pose(from.x() + FLOWER_CREEP_IN * Math.cos(from.heading()),
                from.y() + FLOWER_CREEP_IN * Math.sin(from.heading()), from.heading());
        follower.follow(withSpeedCap(line(from, ahead).constant(from.heading()), true, CREEP_SPEED));
        creeping = true;
        stalledSinceS = -1;
        phaseTimer.reset();
    }

    /** Creep done: Pedro finished, the robot stalled against the FLOWER, or it timed out. */
    private boolean creepDone() {
        double t = phaseTimer.seconds();
        if (!follower.isBusy() || t >= FLOWER_CREEP_TIMEOUT_S) return true;
        boolean stopped = Math.hypot(follower.velocity().vx, follower.velocity().vy) < STALL_SPEED;
        if (t < STALL_IGNORE_S || !stopped) {
            stalledSinceS = -1;
            return false;
        }
        if (stalledSinceS < 0) stalledSinceS = t;
        return t - stalledSinceS >= STALL_TIME_S;
    }

    private void updateStep() {
        Step step = steps[stepIndex];
        switch (step.kind) {
            case SHOOT:
                if (aiming) {
                    double headingError = Math.abs(angleDiffDeg(aimHeading, follower.pose().heading()));
                    if (headingError <= TURN_DONE_DEG || !follower.isBusy()
                            || phaseTimer.seconds() >= TURN_TIMEOUT_S) {
                        aiming = false;
                        Pose p = follower.pose();
                        follower.hold(new Pose(p.x(), p.y(), aimHeading));
                        stepTimer.reset(); // the flywheel/turret wait starts after the turn
                        // The on-target timer may have run out mid-turn: settle again from here.
                        turret.restartSettle();
                    }
                    break;
                }
                // Shoot no matter what, but give each its own capped wait: flywheels up to speed,
                // and the robot on its shot heading with the turret settled on the goal.
                double waitS = stepTimer.seconds();
                boolean flywheelsReady = shooter.readyToShoot() || waitS >= SPINUP_MAX_S;
                boolean onHeading = Math.abs(angleDiffDeg(aimHeading, follower.pose().heading()))
                        <= SHOT_HEADING_TOL_DEG;
                boolean aimed = (onHeading && turret.isOnTarget()) || waitS >= AIM_MAX_S;
                if (!feeding && flywheelsReady && aimed) {
                    transferMotor.setPower(TRANSFER_POWER);
                    intakeMotor.setPower(INTAKE_POWER);
                    feeding = true;
                    phaseTimer.reset();
                }
                if (feeding && phaseTimer.seconds() >= step.feedS) next();
                break;

            case DRIVE:
            case INTAKE_DRIVE:
                boolean pathDone = !follower.isBusy() || phaseTimer.seconds() >= DRIVE_TIMEOUT_S;
                if (!turning && step.passThrough) {
                    Pose p = follower.pose();
                    pathDone |= Math.hypot(step.target.x() - p.x(), step.target.y() - p.y())
                            <= PASS_THROUGH_IN;
                }
                if (turning) {
                    // Turn is done once the heading is close: don't wait for Pedro's full settle
                    // (that could sit for the whole timeout with the dropdown down). The drive
                    // holds the heading and corrects the last few degrees while it moves.
                    double headingError = Math.abs(angleDiffDeg(step.target.heading(),
                            follower.pose().heading()));
                    if (headingError <= TURN_DONE_DEG || !follower.isBusy()
                            || phaseTimer.seconds() >= TURN_TIMEOUT_S) {
                        turning = false;
                        startDrive(step, follower.pose());
                    }
                } else if (step.kind == Kind.INTAKE_DRIVE) {
                    if (creeping) {
                        if (creepDone()) {
                            creeping = false;
                            follower.hold(follower.pose()); // stay pressed in place, intake on
                            dwelling = true;
                            phaseTimer.reset();
                        }
                    } else if (!dwelling && pathDone) {
                        if (step.creep) {
                            startCreep();
                        } else {
                            dwelling = true;
                            phaseTimer.reset();
                        }
                    } else if (dwelling && (!step.dwell || phaseTimer.seconds() >= INTAKE_DWELL_S)) {
                        if (step.leaveIntakeS > 0) {
                            // Keep pulling the last balls in while the robot drives away.
                            intakeTailEndS = autoTimer.seconds() + step.leaveIntakeS;
                        } else {
                            intakeMotor.setPower(0);
                        }
                        dropdownTarget = DROPDOWN_UP;
                        next();
                    }
                } else if (pathDone) {
                    next();
                }
                break;
        }
    }

    private void next() {
        stepIndex++;
        if (stepIndex >= steps.length) {
            stepIndex = steps.length - 1;
            done = true;
            feedOff();
            shooter.stop();
            turret.center();
            follower.hold(follower.pose());
            return;
        }
        enterStep();
    }

    // ===================================================================
    // HELPERS
    // ===================================================================

    private static Pose point(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** Position of `position`, driven with the heading of `headingFrom` (for reversing a leg). */
    private static Pose at(Pose position, Pose headingFrom) {
        return new Pose(position.x(), position.y(), headingFrom.heading());
    }

    /** Turn in place: a tiny 0.5 in path that targets the new heading (team's turnPath). */
    private static Path turnPath(Pose from, double heading) {
        Pose turnEnd = new Pose(from.x() + 0.5 * Math.cos(heading),
                from.y() + 0.5 * Math.sin(heading), heading);
        return line(from, turnEnd).constant(heading);
    }

    /**
     * Degrees to turn in place (CCW positive) so the goal sits SHOT_MAX_TURRET_DEG from straight
     * ahead, on the side the turret already points to (so it doesn't swing all the way across);
     * 0 when the turret can already aim at it.
     */
    private double shotTurnDeg() {
        double bearing = turret.bearingDeg(); // clockwise from the front, from this loop's update
        if (!Double.isFinite(bearing) || Math.abs(bearing) <= SHOT_MAX_TURRET_DEG) return 0;
        double command = turret.commandDeg();
        double side = command != 0 ? Math.signum(command) : Math.signum(bearing);
        // Turning the robot CCW by d degrees changes the goal's clockwise bearing by +d.
        return TurretAim.wrapDeg(side * SHOT_MAX_TURRET_DEG - bearing);
    }

    private static double angleDiffDeg(double a, double b) {
        return Math.toDegrees(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
    }

    private String missingPose() {
        String[] names = {"PICKUP1", "STRAFE1", "CROSS1", "NAV1", "FLOWER1", "BACK1",
                "NAV2", "NAV3", "FLOWER2", "END_POSE"};
        Pose[] poses = {PICKUP1, STRAFE1, CROSS1, NAV1, FLOWER1, BACK1, NAV2, NAV3, FLOWER2, END_POSE};
        for (int i = 0; i < poses.length; i++) {
            if (!FieldLocalizer.isFinite(poses[i])) return names[i] + " is not filled in (UNSET)";
        }
        return null;
    }

    private void feedOff() {
        intakeTailEndS = -1;
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
    }

    /** Whether the current step itself is running the intake (so a leftover run must not stop it). */
    private boolean intakeWanted() {
        Step step = steps[stepIndex];
        return !done && (step.kind == Kind.INTAKE_DRIVE || (step.kind == Kind.SHOOT && feeding));
    }

    /** Command the flower dropdown straight to UP and hold it there (same as TeleOp's liftDropdown). */
    private void liftDropdown() {
        dropdownTarget = dropdownCommand = DROPDOWN_UP;
        dropdownLastNs = System.nanoTime();
        dropdownServo.setPosition(DROPDOWN_UP);
    }

    /** Same sweep as TeleOp Scrimage: full 0 <-> 0.83 travel in DROPDOWN_TRAVEL_S. */
    private void moveDropdown() {
        if (Double.isNaN(dropdownTarget)) return;
        long now = System.nanoTime();
        double dt = dropdownLastNs == 0 ? 0.02 : Math.min(0.05, (now - dropdownLastNs) / 1e9);
        dropdownLastNs = now;
        double error = dropdownTarget - dropdownCommand;
        if (error == 0.0) return;
        double maxStep = Math.abs(DROPDOWN_DOWN - DROPDOWN_UP) / DROPDOWN_TRAVEL_S * dt;
        dropdownCommand = Math.abs(error) <= maxStep ? dropdownTarget
                : dropdownCommand + Math.copySign(maxStep, error);
        dropdownServo.setPosition(dropdownCommand);
    }

    private static Step shoot(String name, double feedS) {
        return new Step(name, Kind.SHOOT, null, feedS, false, false);
    }

    /** Shoot after turning to a set heading (degrees, start-relative like the poses). */
    private static Step shootFacing(String name, double feedS, double headingDeg) {
        Step step = shoot(name, feedS);
        step.shotHeading = Math.toRadians(headingDeg);
        return step;
    }

    private static Step drive(String name, Pose target) {
        return new Step(name, Kind.DRIVE, target, 0, false, false);
    }

    /** Drive that moves on as soon as it is within PASS_THROUGH_IN (no stop and settle). */
    private static Step driveThrough(String name, Pose target) {
        return new Step(name, Kind.DRIVE, target, 0, false, true);
    }

    /** Pickup: dropdown down + intake on while driving, then keep intaking INTAKE_DWELL_S. */
    private static Step pickup(String name, Pose target) {
        Step step = new Step(name, Kind.INTAKE_DRIVE, target, 0, true, false);
        step.slow = true;
        return step;
    }

    /** Flower pickup: slow drive to the flower pose, creep in until pressed on it, then dwell. */
    private static Step flowerPickup(String name, Pose target) {
        Step step = pickup(name, target);
        step.creep = true;
        return step;
    }

    /** Keep the intake running `seconds` into the next step(s) after this pickup ends. */
    private static Step leaveIntake(Step step, double seconds) {
        step.leaveIntakeS = seconds;
        return step;
    }

    /** Dropdown down + intake on while driving, no dwell at the end. */
    private static Step intakeDrive(String name, Pose target) {
        return new Step(name, Kind.INTAKE_DRIVE, target, 0, false, false);
    }
}
