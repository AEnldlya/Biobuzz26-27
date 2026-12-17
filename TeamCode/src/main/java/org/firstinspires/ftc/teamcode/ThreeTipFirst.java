package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Three Tip First (red): Turtle Tracer paths in FIELD coordinates.
 * Preload shot at the start, first pickup to (8, 7) at the red wall (20 in/s from x = 25) with no wait,
 * back to (57, 7): hold 8 s, then shoot 2. Flower pickup toward (10, 48), back to (57, 20) for the final shot.
 * Shooter, turret, intake/transfer and dropdown work the same way as Two Tip Red Auto.
 */
@Autonomous(name = "Three Tip First", group = "Biobuzz", preselectTeleOp = "Red Scrimage TeleOp")
public class ThreeTipFirst extends OpMode {
    static final Alliance ALLIANCE = Alliance.RED;
    static boolean mustCenter(double elapsedS) { return elapsedS >= 29.0; }
    static final double INTAKE_POWER = -0.66;
    static final double TRANSFER_POWER = 1.0;
    // Confirmed on the robot 2026-12-15: 0.0 is UP, 0.83 is DOWN (same as TeleOp: LB up, RB down).
    // A build with these swapped started DOWN at INIT and went UP before the flower.
    static final double DROPDOWN_UP = 0.0;
    static final double DROPDOWN_DOWN = 0.83;
    static final double DROPDOWN_TRAVEL_S = 0.8;
    static final double PICKUP_TOLERANCE_IN = 1.5;

    // First pickup drives to the red wall: 49 in forward from the start (the Pose Finder's
    // "NOW from start" x = 49), which is field x = 57 - 49 = 8. At 9 it still stopped short.
    static final double PICKUP1_X = 8.0;

    private static final PoseFactory P = PoseFactory.degrees();
    static final Pose START = P.of(57.000, 7.000, -180.000);
    static final Pose PICKUP1 = P.of(PICKUP1_X, 7.000, 180.000);
    static final Pose SHOT2 = P.of(57.000, 7.000, 180.000);
    static final Pose FLOWER = P.of(15.000, 48.000, 180.000);
    static final Pose SHOT3 = P.of(57.000, 20.000, 180.000);

    /**
     * Pickup arrival: a fresh pose within +/-1.5 in of the pickup in X AND Y counts as arrived,
     * so pushing into the balls or the wall cannot leave the follower busy forever.
     */
    static boolean pickupReached(ThreeTipFirstSequence.Stage stage, Pose robot, boolean fresh) {
        if (!fresh || !FieldLocalizer.isFinite(robot)) return false;
        Pose target;
        if (stage == ThreeTipFirstSequence.Stage.DRIVE_PICKUP1) target = PICKUP1;
        else if (stage == ThreeTipFirstSequence.Stage.DRIVE_FLOWER) target = FLOWER;
        else return false;
        return Math.abs(robot.x() - target.x()) <= PICKUP_TOLERANCE_IN
                && Math.abs(robot.y() - target.y()) <= PICKUP_TOLERANCE_IN;
    }

    private Follower follower;
    private FieldLocalizer localizer;
    private Hubs hubs;
    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private Servo dropdownServo;
    private ServoTurret turret;
    private ScrimageShooter shooter;
    private Field.CellSide cell;
    private Paths paths;
    private ThreeTipFirstSequence sequence;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private double dropdownCommand = DROPDOWN_UP;
    private long dropdownLastNs;
    private boolean stopped;
    private boolean turretCentered;

    @Override
    public void init() {
        // Raise the flower dropdown during INIT. Start the sweep from its last command (e.g. left
        // DOWN when the previous auto was cut off at the flower): an instant full-travel jump can
        // brown out the Axon and stop it partway. init_loop then sweeps it UP in 0.8 s.
        dropdownServo = hardwareMap.get(Servo.class, "dropdownServo");
        dropdownCommand = dropdownStart(dropdownServo.getPosition());
        dropdownLastNs = System.nanoTime();
        dropdownServo.setPosition(dropdownCommand);
        hubs = new Hubs(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.holdEnd.set(true);
        follower.setPose(START);
        paths = new Paths();
        sequence = new ThreeTipFirstSequence();
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
        shooter = new ScrimageShooter(hardwareMap);
        turret = new ServoTurret(hardwareMap);
        telemetry.addData("Three Tip First start", "(%.1f, %.1f), heading %.0f deg",
                START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.addLine("Dropdown raising. Preload: spin-up 2 s, intake at 2 s, transfer at 2.5 s; depart after 3 s.");
        telemetry.update();
    }

    /** Sweep start: the last commanded position, clamped to the dropdown's travel; else UP. */
    static double dropdownStart(double lastCommand) {
        if (!Double.isFinite(lastCommand)) return DROPDOWN_UP;
        double low = Math.min(DROPDOWN_UP, DROPDOWN_DOWN);
        double high = Math.max(DROPDOWN_UP, DROPDOWN_DOWN);
        return Math.max(low, Math.min(high, lastCommand));
    }

    @Override
    public void init_loop() {
        hubs.clearCache();
        follower.update();
        moveDropdown(); // sequence is IDLE, so this sweeps toward UP
        telemetry.addData("Localization", localizer.status());
        telemetry.addData("Dropdown", "%s (%.2f)",
                dropdownCommand == DROPDOWN_UP ? "UP" : "raising", dropdownCommand);
        telemetry.update();
    }

    @Override
    public void start() {
        // Finish any remaining sweep up (normally already UP after INIT).
        moveDropdown();
        autoTimer.reset();
        sequence.start(0.0);
        follower.hold(START);
        shooter.setEnabled(true);
        // Begin spin-up immediately at START for the preload shot.
        hubs.clearCache();
        follower.update();
        updateTracking();
        applyMechanisms();
    }

    @Override
    public void loop() {
        if (stopped) return;
        hubs.clearCache();
        follower.update();
        if (!turretCentered && mustCenter(autoTimer.seconds())) {
            turret.center();
            turretCentered = true;
            shooter.stop();
        }
        ThreeTipFirstSequence.Stage previous = sequence.stage();
        double nowS = autoTimer.seconds();
        boolean pickupArrived = pickupReached(previous, follower.pose(), localizer.isReady());
        if (pickupArrived && follower.isBusy()) {
            follower.stop();
            follower.drivetrain.stop();
            // Stay at the accepted position instead of chasing the exact pickup coordinate.
            follower.hold(follower.pose());
        }
        sequence.update(nowS, pickupArrived || !follower.isBusy());
        if (sequence.stage() != previous) enterStage();
        if (sequence.stage() == ThreeTipFirstSequence.Stage.DONE) {
            stop();
            requestOpModeStop();
            return;
        }
        updateTracking();
        applyMechanisms();
        moveDropdown();
        telemetry.addData("Three Tip stage", sequence.stage());
        telemetry.addData("Stage / auto time", "%.2f / %.2f s", sequence.elapsedS(), autoTimer.seconds());
        telemetry.addData("Field pose", "X %.2f Y %.2f heading %.1f",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Intake / transfer", "%s / %s", sequence.intakeOn(), sequence.transferOn());
        telemetry.addData("Dropdown target / command", "%s / %.3f",
                sequence.dropdownDown() ? "DOWN" : "UP", dropdownCommand);
        telemetry.addData("Localization", localizer.status());
        turret.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        telemetry.update();
    }

    private void updateTracking() {
        // Paths are already field coordinates. Reject stale Pinpoint samples just as TeleOp does.
        Pose robot = localizer.isReady() ? follower.pose() : null;
        if (robot != null) cell = RedGoalDistance.closestCell(robot, cell, ALLIANCE);
        Pose goal = robot != null ? Field.cellAimPoint(ALLIANCE, cell) : null;
        if (!turretCentered) {
            turret.update(robot, goal, false);
            shooter.update(robot, goal, cell);
        }
    }

    private void applyMechanisms() {
        intakeMotor.setPower(!turretCentered && sequence.intakeOn() ? INTAKE_POWER : 0.0);
        transferMotor.setPower(!turretCentered && sequence.transferOn() ? TRANSFER_POWER : 0.0);
        // Do not re-enable every loop: ScrimageShooter retains its encoder-fault shutdown.
    }

    private void enterStage() {
        switch (sequence.stage()) {
            case DRIVE_PICKUP1:
                follower.follow(paths.driveToPickup1);
                break;
            case DRIVE_SHOT2:
                follower.follow(paths.backToShoot);
                break;
            case DRIVE_FLOWER:
                follower.follow(paths.driveToFlower);
                break;
            case DRIVE_SHOT3:
                follower.follow(paths.backToShoot3);
                break;
            default:
                break;
        }
    }

    private void moveDropdown() {
        long now = System.nanoTime();
        double dt = Math.min(0.05, Math.max(0.0, (now - dropdownLastNs) / 1e9));
        dropdownLastNs = now;
        double target = sequence.dropdownDown() ? DROPDOWN_DOWN : DROPDOWN_UP;
        double error = target - dropdownCommand;
        double maxStep = Math.abs(DROPDOWN_DOWN - DROPDOWN_UP) / DROPDOWN_TRAVEL_S * dt;
        dropdownCommand += Math.max(-maxStep, Math.min(maxStep, error));
        dropdownServo.setPosition(dropdownCommand);
    }

    @Override
    public void stop() {
        stopped = true;
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
        if (shooter != null) shooter.stop();
        if (turret != null) turret.center();
        turretCentered = true;
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    // First pickup: full speed to x = 25, then this cap the rest of the way into the balls.
    // From full speed it takes ~9 in to brake to 20 in/s, so it is capped by about x = 16.
    // Was 10 in/s from x = 35: too slow, the final shot ran out of time.
    static final double PICKUP1_SLOW_FROM_X = 25.0;
    static final double PICKUP1_SLOW_IN_PER_S = 20.0;

    /** The Turtle Tracer export ("ThreeTipRight"). Export names in comments. */
    static final class Paths {
        final Path driveToPickup1, pickup1Slow, backToShoot, driveToFlower, backToShoot3;

        Paths() {
            // DriveToShoot: start -> first pickup at the wall (the export ended at x = 10). Split so
            // the end is slow: the speed cap applies only while following the second segment.
            Path pickup1Fast = line(P.of(57.000, 7.000, 0.0), P.of(PICKUP1_SLOW_FROM_X, 7.000, 0.0))
                    .constant(Math.toRadians(180));
            pickup1Slow = line(P.of(PICKUP1_SLOW_FROM_X, 7.000, 0.0), P.of(PICKUP1_X, 7.000, 0.0))
                    .constant(Math.toRadians(180))
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(PICKUP1_SLOW_IN_PER_S));
            driveToPickup1 = path(pickup1Fast, pickup1Slow);
            // BackToShoot: first pickup -> shot 2.
            backToShoot = line(P.of(PICKUP1_X, 7.000, 0.0), P.of(57.000, 7.000, 0.0))
                    .constant(Math.toRadians(180));
            // line3: shot 2 -> flower.
            driveToFlower = curve(P.of(57.000, 7.000, 0.0), P.of(50.000, 49.000, 0.0),
                    P.of(10.000, 48.000, 0.0))
                    .constant(Math.toRadians(180));
            // backTooShoot: flower -> final shot.
            backToShoot3 = curve(P.of(10.000, 48.000, 0.0), P.of(57.000, 49.000, 0.0),
                    P.of(57.000, 20.000, 0.0))
                    .constant(Math.toRadians(180));
        }
    }
}
