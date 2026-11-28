package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED AUTO (Pedro 3), shooting while moving:
 *   4 preloads (shot on the move) -> pull 4 POLLEN from flower 1 -> cross the field ->
 *   shoot on the move -> pull 4 POLLEN from flower 2 -> shoot on the move -> PARK in LOADING ZONE.
 *
 * The ONLY thing to edit is the coordinate block. Every path, intake, aim and shot is automatic.
 *
 * Mechanisms are the ones TeleOp Scrimage uses (the working robot): the two Axon turret servos
 * (ServoTurret / ServoTurretAim), the dual shooter with its controller and TeleOpShotRegression
 * RPM + aimServo (ScrimageShooter), intakeMotor at -0.66 and transferMotor at 1.0 to feed.
 * Shooting while moving: the turret and the shot fit aim at where the CELL will be relative to
 * the robot when the ball lands (ShotTable.TIME_OF_FLIGHT_S, measured ~1.0 s).
 *
 * Rules this follows (BIOBUZZ Competition Manual TU11):
 *   G402  stay on the red side (x < 72) for all of AUTO.
 *   G407  never CONTROL more than 4 SCORING ELEMENTS: fire all 4 before intaking 4 more.
 *   G418  POLLEN may only be removed from the BOTTOM of a FLOWER (Retrieval Opening).
 *   10.5.4 PARK = at least partially in your LOADING ZONE at the end of AUTO (5 pts);
 *          LEAVE = not touching the wall (3 pts).
 */
@Autonomous(name = "RED AUTO", group = "Biobuzz", preselectTeleOp = "TeleOp Scrimage")
public class RedAuto extends OpMode {
    private static final Alliance ALLIANCE = Alliance.RED;
    private static final double UNSET = Double.NaN;

    // ===================== FILL IN YOUR COORDINATES HERE =====================
    // point(X inches, Y inches, heading DEGREES) for the robot CENTER, RELATIVE TO THE START:
    // the robot is (0, 0, 0) where it starts auto. +X = forward (the way it faced at the start),
    // +Y = left, heading = degrees turned from the start heading (CCW/left positive).
    // Record these with the "Red Auto Pose Finder" TeleOp and paste its lines here.
    // (point() converts them to field coordinates using Field.RED_START for aiming and checks.)
    //
    // Landmarks in these start-relative numbers, for the start at Field.RED_START = field
    // (48, 7.5) facing away from the audience (manual Figs 9-2/9-4/10-2, approximate):
    //   red CELL aim points       ~(49.5, -11) audience side, ~(79.5, -11) far side
    //   field center line         X = 64.5 (less = audience half, more = far half)
    //   red side of the field     Y >= -13.7 (more negative = toward blue side, G402)
    //   HIVE frame base           X 44..85, Y -49..1 (drive around it on the LEFT, Y > ~10)
    //   red-wall FLOWER           robot center ~(40.5, 36) heading 90 (turned left)
    //   far-wall FLOWER           robot center ~(124.5, 0) heading 0 (straight ahead)
    //   red LOADING ZONE (park)   X 88.5..112.5, Y 37..48
    // FLOWER examples assume the intake is on the FRONT; change them if it isn't.
    //
    // A "shot" pose is where a SHOOTING DRIVE ENDS. The robot fires while driving there; if balls
    // are left when it arrives, it stops there and finishes firing.
    // Give shot poses a heading roughly TOWARD the CELL so the turret stays near its center:
    // e.g. far-half FAR shots ~180-225 here (facing back toward the audience/HIVE), not 0.
    // INIT refuses a shot pose that needs more than ~146 deg of turret.
    //
    // SHOT ZONES: the TeleOp shot calibration only covers ~39-53 in from the CELL at -23..+36 deg
    // approach, so each shot pose (where leftover balls are fired standing) must END inside:
    //   preload / AUDIENCE CELL   X -1.5..15,   Y -13.5..9   (the start is inside)
    //   shots 2-3 / FAR CELL      X 117..133.5, Y -13.5..9   (the far-wall FLOWER spot is inside)
    // INIT refuses a shot pose outside its zone. The Pose Finder warns about it live.

    // Start = (0, 0, 0). The auto DRIVES purely on these start-relative numbers: tracking is set to
    // (0, 0, 0) at INIT exactly like the Pose Finder, so it goes where you recorded. Only the
    // turret/shooter aim (and the warnings) need the field: they convert through Field.RED_START,
    // which must be where the robot really starts on the field for the shots to aim right.
    private final Pose startPose        = new Pose(0, 0, 0);

    // 1. PRELOAD: fired RIGHT WHERE THE ROBOT STARTS (0, 0, 0), as soon as the shooter is spun
    //    up. No position checks: wherever you place the robot is the right spot.

    // 2. FLOWER 1:
    //    flower1TurnPose  = turn in place to 180° before driving (keeps turn and drive separate).
    //    flower1EntryPose = BEFORE the FLOWER: just in front of it, intake lined up, not touching.
    //    flower1EndPose   = AT the FLOWER: intake at its bottom Retrieval Opening.
    //    The dropdown goes down (0.83) on the way to the entry; then the robot creeps entry -> end
    //    with the intake ON and keeps intaking FLOWER_INTAKE_SECONDS so all 4 POLLEN drop out.
    //    The dropdown comes back up (0.0) when the pickup is done.
    private final Pose flower1TurnPose  = point(0, 0, 180);
    private final Pose flower1EntryPose = point(20.3, -4, 180);
    private final Pose flower1EndPose   = point(-.5, -3, 180);

    // 3. CROSS THE FIELD between the red wall and the HIVE frame (straight lines between points).
    private final Pose crossingNearPose = point(31.1, -.02, 180);
    private final Pose crossingFarPose  = point(75, 7.9, 180);

    // 4. SHOT 2: fired while driving crossingFar -> here, at SHOT_2_CELL.
    private final Pose farShotPose      = point(95.8, 15.2, 180);

    // 5. FLOWER 2: same as flower 1 (entry = BEFORE the FLOWER, end = AT its bottom opening).
    private final Pose flower2EntryPose = point(105, 7.3, 0);
    private final Pose flower2EndPose   = point(115, 7.3 , 0);

    // 6. SHOT 3: fired while driving flower2End -> here, at SHOT_3_CELL.
    private final Pose finalShotPose    = point(105, 7.3, 0);

    // 7. PARK: must be at least partly in the red LOADING ZONE (X 88.5..112.5, Y 37..48) for 5 pts.
    private final Pose parkPose         = point(100, 28, 0);

    // Which red CELL each later volley aims at. Red starts with the AUDIENCE CELL up. When enough
    // balls land in the up CELL the HIVE TIPS (20 pts) and the OTHER CELL comes up. FAR assumes the
    // preload tipped it. If shot 2 also tips it, the AUDIENCE CELL is up again for shot 3: then set
    // SHOT_3_CELL = AUDIENCE and put finalShotPose on the audience half. The robot cannot sense
    // a tip. FAR needs the shot pose on the far half (X > 64.5 here), AUDIENCE the audience half
    // (X < 64.5) - the CELL opens away from the field center.
    private static final Field.CellSide SHOT_2_CELL = Field.CellSide.FAR;
    private static final Field.CellSide SHOT_3_CELL = Field.CellSide.FAR;
    // ======================= END OF COORDINATE BLOCK ========================

    // Same powers as TeleOp Scrimage: right trigger intake -0.66, A button transfer 1.0.
    // Feeding runs both (in TeleOp the intake is normally still on while A feeds).
    private static final double INTAKE_POWER = -0.66;
    private static final double TRANSFER_FEED_POWER = 1.0;
    // dropdownServo: same endpoints and sweep as TeleOp Scrimage (LB 0.0 up, RB 0.83 down).
    // An instant full-travel command stalls it partway, so it sweeps over DROPDOWN_TRAVEL_SECONDS.
    private static final double DROPDOWN_UP = 0.0;
    private static final double DROPDOWN_DOWN = 0.83;
    private static final double DROPDOWN_TRAVEL_SECONDS = 0.8;

    // Tuning (not coordinates). Feed times are FEED-ON time; there is no ball counter.
    // Each volley is 4 balls (4 preloads, 4 POLLEN per FLOWER, G407 max 4).
    // 11/17 video: the balls left the shooter within ~0.5 s of each other from 48 in.
    private static final int BALLS_PER_VOLLEY = 4;
    private static final double FEED_SECONDS_PER_BALL = 0.25;
    private static final double PRELOAD_FEED_SECONDS = BALLS_PER_VOLLEY * FEED_SECONDS_PER_BALL + 0.3;
    // Collected balls get extra margin: they may sit less evenly in the intake.
    private static final double COLLECTED_FEED_SECONDS = BALLS_PER_VOLLEY * FEED_SECONDS_PER_BALL + 0.5;
    private static final double FLOWER_INTAKE_SECONDS = 2.0;           // intake ON at the FLOWER
    private static final double DRIVE_SPEED_IN_PER_SEC = 20.0;          // cap for plain DRIVE steps
    private static final double SHOOT_DRIVE_SPEED_IN_PER_SEC = 24.0;   // path speed while shooting
    private static final double SHOOT_MAX_SPEED_IN_PER_SEC = 30.0;     // never feed faster than this
    private static final double INTAKE_SPEED_IN_PER_SEC = 12.0;
    // AUTO is 30 s. From this time on, whatever is happening, drive straight to park.
    private static final double GO_PARK_BY_SECONDS = 26.0;
    // Longest a shot waits for the flywheels before feeding anyway ("shoot no matter what").
    private static final double SPINUP_MAX_SECONDS = 1.5;
    private static final double ARRIVAL_SETTLE_SECONDS = 0.15;
    private static final double DRIVE_TIMEOUT_SECONDS = 13.0;
    private static final double SHOOT_TIMEOUT_SECONDS = 6.0;
    private static final double POSITION_TOLERANCE_IN = 1.5;
    private static final double HEADING_TOLERANCE_DEG = 3.0;
    private static final double STOP_SPEED_IN_PER_SEC = 2.0;
    private static final double STOP_TURN_DEG_PER_SEC = 5.0;
    // Robot is 14 x 15 in; half its diagonal is ~10.3 in, so a center at x <= 61.7 keeps the
    // whole robot on the red side at any heading (G402).
    private static final double ROBOT_HALF_DIAGONAL_IN = 10.3;
    private static final double ROBOT_HALF_WIDTH_IN = 7.0;
    // Servo turret travel is about +/-156 deg (ServoTurretAim.MAX_ANGLE_DEG). A shot must END
    // needing at most 10 deg less than that, so the turret is never pinned at its limit there.
    private static final double MAX_SHOT_TURRET_DEG = ServoTurretAim.MAX_ANGLE_DEG - 10.0;
    private static final double LOADING_ZONE_DEPTH_IN = 11.0;
    private static final double LOADING_ZONE_MIN_Y = 96.0;
    private static final double LOADING_ZONE_MAX_Y = 120.0;

    private Hubs hubs;
    private Follower follower;
    private FieldLocalizer localization;
    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private ScrimageShooter shooter;
    private ServoTurret turret;
    private Servo dropdownServo;
    private double dropdownTarget = Double.NaN;
    private double dropdownCommand = Double.NaN;
    private long dropdownLastNs;
    private Field.CellSide aimCell;
    private Step[] steps;
    private int stepIndex;
    private boolean initialized;
    private boolean running;
    private boolean feeding;
    private boolean parkingEarly;
    private long autoStartNs;
    private long stepStartedNs;
    private long settledSinceNs;
    private long readySinceNs;
    private long dwellStartedNs;
    private long previousLoopNs;
    private double feedElapsedSeconds;
    private String status = "Fill in the coordinate block";
    private List<String> warnings = new ArrayList<>();

    /**
     * DRIVE: travel. INTAKE_DRIVE: creep into a FLOWER with the intake on, then keep intaking.
     * SHOOT_DRIVE: fire while driving. PARK: final drive into the LOADING ZONE.
     * TURN: rotate in place (no translation); waits for the heading to settle before continuing.
     */
    private enum Action { DRIVE, INTAKE_DRIVE, SHOOT_HERE, SHOOT_DRIVE, PARK, TURN }

    private static final class Step {
        final String name;
        final Action action;
        final Pose target;
        final Field.CellSide cell;
        final double seconds;

        Step(String name, Action action, Pose target, Field.CellSide cell, double seconds) {
            this.name = name;
            this.action = action;
            this.target = target;
            this.cell = cell;
            this.seconds = seconds;
        }
    }

    /** The complete route, in order. The last step must be the PARK step. */
    private void buildRoutine() {
        steps = new Step[] {
                new Step("Shoot preload at the start", Action.SHOOT_HERE, startPose,
                        Field.startingUpCell(ALLIANCE), PRELOAD_FEED_SECONDS),
                new Step("Turn to face flower 1", Action.TURN, flower1TurnPose, null, 0.0),
                drive("Approach flower 1", flower1EntryPose),
                collect("Intake from flower 1", flower1EndPose),
                drive("Cross field: near point", crossingNearPose),
                drive("Cross field: far point", crossingFarPose),
                shootDrive("Shoot flower 1 balls on the move", farShotPose,
                        SHOT_2_CELL, COLLECTED_FEED_SECONDS),
                drive("Approach flower 2", flower2EntryPose),
                collect("Intake from flower 2", flower2EndPose),
                shootDrive("Shoot flower 2 balls on the move", finalShotPose,
                        SHOT_3_CELL, COLLECTED_FEED_SECONDS),
                new Step("Park in the LOADING ZONE", Action.PARK, parkPose, null, 0.0)
        };
    }

    @Override
    public void init() {
        FtcDashboard.getInstance();
        buildRoutine();
        String problem = missingCoordinate();
        if (problem != null) {
            status = "WILL NOT RUN - " + problem;
            telemetry.addLine(status);
            telemetry.update();
            return;
        }
        warnings = coordinateWarnings();

        hubs = new Hubs(hardwareMap);
        follower = Constants.create(hardwareMap);
        localization = (FieldLocalizer) follower.localizer;
        follower.setPose(startPose);
        follower.holdEnd.set(true);
        // Same names/directions as TeleOp Scrimage (both left at the default FORWARD there).
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        // Not commanded during INIT (robot stays in its starting configuration until START).
        dropdownServo = hardwareMap.get(Servo.class, "dropdownServo");
        feedOff();
        shooter = new ScrimageShooter(hardwareMap);
        // Centers both turret servos at 0.5 (shooter facing the robot's front), like TeleOp.
        turret = new ServoTurret(hardwareMap);
        hubs.clearCache();
        initialized = true;
        status = "Ready when localization is ready; keep the robot still during INIT";
    }

    @Override
    public void init_loop() {
        if (initialized) {
            hubs.clearCache();
            follower.update();
        }
        addTelemetry();
    }

    @Override
    public void start() {
        if (!initialized) return;
        hubs.clearCache();
        follower.update();
        if (!localization.isReady()) {
            finish("STOPPED: localization was not ready at START");
            return;
        }
        // Shooter and turret stay live until the last shot so every shot starts already spun
        // up and aimed; only the CELL changes between shots.
        shooter.setEnabled(true);
        running = true;
        stepIndex = 0;
        previousLoopNs = nowNanos();
        autoStartNs = previousLoopNs;
        enterStep(previousLoopNs);
    }

    @Override
    public void loop() {
        if (!initialized) {
            addTelemetry();
            return;
        }
        Constants.applyTuning();
        hubs.clearCache();
        follower.update();
        long now = nowNanos();
        double dt = Math.max(0.0, (now - previousLoopNs) / 1e9);
        previousLoopNs = now;

        if (running && !localization.isReady()) {
            finish("STOPPED: localization lost during " + steps[stepIndex].name);
        }
        if (running && !parkingEarly && steps[stepIndex].action != Action.PARK
                && (now - autoStartNs) / 1e9 >= GO_PARK_BY_SECONDS) {
            goPark(now, "Out of time at " + steps[stepIndex].name);
        }
        if (running) {
            updateAimAndShooter();
            moveDropdown();
            updateStep(now, dt);
        }
        addTelemetry();
    }

    /**
     * Turret and shot settings for the CELL of the current/next shot. Both aim at where the CELL
     * will be relative to the robot when the ball lands (lead for shooting while moving).
     */
    private void updateAimAndShooter() {
        if (aimCell == null) {
            shooter.update(null, null, null);
            return;
        }
        // Tracking is start-relative; the CELLS are field positions, so convert the robot.
        Pose pose = toField(follower.pose());
        com.pedropathing.math.Velocity velocity = toField(follower.velocity());
        Pose cell = Field.cellAimPoint(ALLIANCE, aimCell);
        double flightTime = ShotTable.timeOfFlight(RedGoalDistance.distanceFromTurret(pose, cell));
        if (!Double.isFinite(flightTime)) flightTime = 1.0;
        turret.updateAuto(pose, velocity, cell, flightTime);
        Pose leadCell = new Pose(cell.x() - velocity.vx * flightTime, cell.y() - velocity.vy * flightTime);
        shooter.update(pose, leadCell, aimCell);
    }

    private void enterStep(long now) {
        feedOff();
        feeding = false;
        feedElapsedSeconds = 0.0;
        settledSinceNs = 0;
        readySinceNs = 0;
        dwellStartedNs = 0;
        stepStartedNs = now;
        Step step = steps[stepIndex];
        if (!parkingEarly) status = step.name;

        // Aim at the CELL of the current/next shot so the turret is pre-aimed on arrival.
        aimCell = nextShotCell();
        // No shots left: stop the shooter (the turret servos just hold their last position).
        if (aimCell == null) shooter.stop();

        Pose from = follower.pose();
        if (step.action == Action.SHOOT_HERE) {
            // Preload: stay exactly where the robot is. Wherever it was placed is the right spot.
            follower.hold(from);
        } else if (Math.hypot(from.x() - step.target.x(), from.y() - step.target.y()) < 0.01) {
            // Shooting at START, repeated positions, and in-place heading changes.
            follower.hold(step.target);
        } else if (step.action == Action.INTAKE_DRIVE) {
            follower.follow(line(from, step.target).linear(from, step.target)
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(INTAKE_SPEED_IN_PER_SEC)));
        } else if (step.action == Action.SHOOT_DRIVE) {
            follower.follow(line(from, step.target).linear(from, step.target)
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(SHOOT_DRIVE_SPEED_IN_PER_SEC)));
        } else {
            follower.follow(line(from, step.target).linear(from, step.target)
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(DRIVE_SPEED_IN_PER_SEC)));
        }
        if (step.action == Action.INTAKE_DRIVE) intakeMotor.setPower(INTAKE_POWER);

        // Dropdown down while approaching a FLOWER and during the pickup; up otherwise.
        boolean nextIsPickup = stepIndex + 1 < steps.length
                && steps[stepIndex + 1].action == Action.INTAKE_DRIVE;
        dropdownTarget = step.action == Action.INTAKE_DRIVE || (nextIsPickup && !parkingEarly)
                ? DROPDOWN_DOWN : DROPDOWN_UP;
    }

    /** Sweep the dropdown toward its target: full 0 <-> 0.83 travel in DROPDOWN_TRAVEL_SECONDS. */
    private void moveDropdown() {
        if (Double.isNaN(dropdownTarget)) return;
        long now = nowNanos();
        if (Double.isNaN(dropdownCommand)) {
            // The robot starts auto with the dropdown UP (starting configuration), so an UP
            // target sends nothing and the first DOWN sweeps from UP.
            dropdownCommand = DROPDOWN_UP;
            dropdownLastNs = now;
        }
        double dt = Math.min(0.05, (now - dropdownLastNs) / 1e9);
        dropdownLastNs = now;
        double error = dropdownTarget - dropdownCommand;
        if (error == 0.0) return;
        double maxStep = Math.abs(DROPDOWN_DOWN - DROPDOWN_UP) / DROPDOWN_TRAVEL_SECONDS * dt;
        dropdownCommand = Math.abs(error) <= maxStep ? dropdownTarget
                : dropdownCommand + Math.copySign(maxStep, error);
        dropdownServo.setPosition(dropdownCommand);
    }

    /** Intake and transfer off (between steps, and whenever a shot is not ready). */
    private void feedOff() {
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (transferMotor != null) transferMotor.setPower(0.0);
    }

    private Field.CellSide nextShotCell() {
        for (int i = stepIndex; i < steps.length; i++) {
            if (steps[i].action == Action.SHOOT_DRIVE || steps[i].action == Action.SHOOT_HERE) {
                return steps[i].cell;
            }
        }
        return null;
    }

    private void updateStep(long now, double dt) {
        Step step = steps[stepIndex];
        double elapsed = (now - stepStartedNs) / 1e9;
        switch (step.action) {
            case TURN:
                updateTurn(step, now, elapsed);
                return;
            case INTAKE_DRIVE:
                updateIntake(step, now, elapsed);
                return;
            case SHOOT_HERE:
            case SHOOT_DRIVE:
                updateShot(step, now, dt, elapsed);
                return;
            default:
                updateDrive(step, now, elapsed);
        }
    }

    /**
     * A drive is done as soon as Pedro says the path is finished (its own end checks), or after
     * DRIVE_TIMEOUT_SECONDS. Either way the auto just carries on to the next point from wherever
     * the robot actually is - it never waits to be exactly on a point.
     */
    private void updateDrive(Step step, long now, double elapsed) {
        if (!follower.isBusy() || elapsed >= DRIVE_TIMEOUT_SECONDS) {
            advance(now);
        }
    }

    /** A turn-in-place is done when the heading has settled, or after DRIVE_TIMEOUT_SECONDS. */
    private void updateTurn(Step step, long now, double elapsed) {
        if (atRestAt(step.target) || elapsed >= DRIVE_TIMEOUT_SECONDS) {
            advance(now);
        }
    }

    /**
     * The FLOWER is in the way of the exact end pose, so arrival = Pedro finished the path
     * (reached it, or its own end timeout while pressed against the FLOWER). Then keep the
     * intake running so the POLLEN stack drops out of the Retrieval Opening one by one.
     */
    private void updateIntake(Step step, long now, double elapsed) {
        if (dwellStartedNs == 0 && (!follower.isBusy() || elapsed >= DRIVE_TIMEOUT_SECONDS)) {
            dwellStartedNs = now;
        }
        if (dwellStartedNs != 0 && (now - dwellStartedNs) / 1e9 >= FLOWER_INTAKE_SECONDS) {
            advance(now);
        }
    }

    /** The path keeps running; feed whenever the moving shot is valid. */
    private void updateShot(Step step, long now, double dt, double elapsed) {
        if (feeding) feedElapsedSeconds += dt;
        if (feedElapsedSeconds >= step.seconds) {
            advance(now);
            return;
        }
        if (elapsed >= SHOOT_TIMEOUT_SECONDS) {
            // Balls may still be in the robot. Picking up 4 more could break G407 (max 4), so
            // skip ahead to the next shot if there is one, else park.
            skipToNextShotOrPark(now, "Shot timeout at " + step.name);
            return;
        }
        // Shoot no matter what: the only wait is for the flywheels to reach speed (capped at
        // SPINUP_MAX_SECONDS). No position, turret or field checks. Once feeding starts it keeps
        // feeding, like holding A in TeleOp, until the volley's feed time is done.
        if (!feeding && (shooter.readyToShoot() || elapsed >= SPINUP_MAX_SECONDS)) {
            transferMotor.setPower(TRANSFER_FEED_POWER);
            intakeMotor.setPower(INTAKE_POWER);
            feeding = true;
        }
    }

    private double speed() {
        return Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    private boolean atRestAt(Pose target) {
        Pose actual = follower.pose();
        double angleError = Math.atan2(Math.sin(target.heading() - actual.heading()),
                Math.cos(target.heading() - actual.heading()));
        return Math.hypot(target.x() - actual.x(), target.y() - actual.y()) <= POSITION_TOLERANCE_IN
                && Math.abs(Math.toDegrees(angleError)) <= HEADING_TOLERANCE_DEG
                && speed() <= STOP_SPEED_IN_PER_SEC
                && Math.abs(Math.toDegrees(follower.velocity().omega)) <= STOP_TURN_DEG_PER_SEC;
    }

    private void advance(long now) {
        feedOff();
        feeding = false;
        stepIndex++;
        if (stepIndex >= steps.length) finish(parkingEarly ? status + " -> parked" : "DONE: parked");
        else enterStep(now);
    }

    private void goPark(long now, String reason) {
        parkingEarly = true;
        status = reason + " -> going to park";
        stepIndex = steps.length - 1;
        enterStep(now);
    }

    private void skipToNextShotOrPark(long now, String reason) {
        for (int i = stepIndex + 1; i < steps.length; i++) {
            if (steps[i].action == Action.SHOOT_DRIVE) {
                stepIndex = i;
                enterStep(now);
                status = reason + " -> " + steps[i].name;
                return;
            }
        }
        goPark(now, reason);
    }

    private void finish(String message) {
        running = false;
        status = message;
        stopHardware();
    }

    @Override
    public void stop() {
        running = false;
        stopHardware();
    }

    private void stopHardware() {
        feeding = false;
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        feedOff();
        if (shooter != null) shooter.stop();
    }

    private void addTelemetry() {
        telemetry.addData("Red auto", status);
        if (!running && !warnings.isEmpty()) {
            telemetry.addLine("WARNINGS (auto still runs; the robot drives your start-relative points):");
            for (String warning : warnings) telemetry.addLine("  - " + warning);
        }
        if (initialized) {
            telemetry.addData("Step", "%d / %d", Math.min(stepIndex + 1, steps.length), steps.length);
            if (running) telemetry.addData("AUTO time", "%.1f s", (nowNanos() - autoStartNs) / 1e9);
            Pose pose = follower.pose();
            telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Speed", "%.1f in/s", speed());
            telemetry.addData("Feed-on time", "%.2f seconds", feedElapsedSeconds);
            localization.addTelemetry(telemetry);
            turret.addTelemetry(telemetry);
            shooter.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    /** The only thing that blocks INIT: a point that was never filled in (still UNSET). */
    private String missingCoordinate() {
        if (!FieldLocalizer.isFinite(Field.RED_START)) return "Field.RED_START is not a valid pose";
        for (Step step : steps) {
            if (!FieldLocalizer.isFinite(step.target)) return step.name + " is not filled in (UNSET)";
        }
        return null;
    }

    /**
     * Problems that do NOT stop the auto. Driving only uses your start-relative numbers, so it
     * works from wherever the robot really starts. These checks use field positions through
     * Field.RED_START: if RED_START is not where the robot really starts, they (and the turret
     * aim) are wrong, and fixing RED_START is the first thing to do.
     */
    private List<String> coordinateWarnings() {
        List<String> warnings = new ArrayList<>();
        for (Step step : steps) {
            Pose target = toField(step.target);
            if (!validPoint(target)) {
                warnings.add(step.name + ": off the field (check Field.RED_START matches the real start)");
                continue;
            }
            if (target.x() > Field.CENTER - ROBOT_HALF_DIAGONAL_IN) {
                warnings.add(step.name + ": near/past the field center, off the red side (G402)");
            }
            if (step.action == Action.SHOOT_DRIVE) {
                if (!Field.isOnOpeningSide(target, step.cell)) {
                    warnings.add(step.name + ": a " + step.cell + " shot should end on the "
                            + (step.cell == Field.CellSide.FAR ? "far" : "audience") + " half");
                }
                double turretDeg = standingTurretAngleDeg(target, step.cell);
                if (!(Math.abs(turretDeg) <= MAX_SHOT_TURRET_DEG)) {
                    warnings.add(String.format("%s: turret needs %.0f deg (limit %.0f): face the CELL more",
                            step.name, turretDeg, MAX_SHOT_TURRET_DEG));
                }
                String calibration = ScrimageShooter.calibrationProblem(target, step.cell);
                if (calibration != null) warnings.add(step.name + ": outside shot calibration: " + calibration);
            }
        }
        Pose park = toField(parkPose);
        if (park.x() - ROBOT_HALF_WIDTH_IN >= LOADING_ZONE_DEPTH_IN
                || park.y() + ROBOT_HALF_WIDTH_IN <= LOADING_ZONE_MIN_Y
                || park.y() - ROBOT_HALF_WIDTH_IN >= LOADING_ZONE_MAX_Y) {
            warnings.add("parkPose: not in the red LOADING ZONE (no PARK points)");
        }
        return warnings;
    }

    /** Turret angle (clockwise from robot forward) to hit the CELL standing still at this pose. */
    private static double standingTurretAngleDeg(Pose pose, Field.CellSide cell) {
        Pose aim = Field.cellAimPoint(ALLIANCE, cell);
        TurretAim.Solution s = TurretAim.solve(pose.x(), pose.y(), pose.heading(), 0, 0, 0,
                aim.x(), aim.y(), ServoTurretAim.PIVOT_FORWARD_IN, ServoTurretAim.PIVOT_LEFT_IN, 0, 0, null);
        return s.valid ? s.angleDeg : Double.NaN;
    }

    private static boolean validPoint(Pose pose) {
        return FieldLocalizer.isFinite(pose) && pose.x() >= 0 && pose.x() <= Field.SIZE
                && pose.y() >= 0 && pose.y() <= Field.SIZE;
    }

    /** Start-relative pose (X forward, Y left, heading degrees from the start). Driven as-is. */
    private static Pose point(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    /** Start-relative -> field, only for aiming at the CELLS and for the warnings. */
    private static Pose toField(Pose relative) {
        return Field.redStartToField(relative);
    }

    /** Start-relative velocity -> field velocity (rotate by the start heading). */
    private static com.pedropathing.math.Velocity toField(com.pedropathing.math.Velocity v) {
        double h0 = Field.RED_START.heading();
        double c = Math.cos(h0), s = Math.sin(h0);
        return new com.pedropathing.math.Velocity(c * v.vx - s * v.vy, s * v.vx + c * v.vy, v.omega);
    }

    private static Step drive(String name, Pose target) {
        return new Step(name, Action.DRIVE, target, null, 0.0);
    }

    private static Step collect(String name, Pose target) {
        return new Step(name, Action.INTAKE_DRIVE, target, null, 0.0);
    }

    private static Step shootDrive(String name, Pose target, Field.CellSide cell, double seconds) {
        return new Step(name, Action.SHOOT_DRIVE, target, cell, seconds);
    }

    // Clock seam for desktop sequence checks; normal FTC use uses the monotonic clock.
    long nowNanos() {
        return System.nanoTime();
    }
}
