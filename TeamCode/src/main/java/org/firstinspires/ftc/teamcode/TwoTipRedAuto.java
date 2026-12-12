package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Turtle Tracer paths in FIELD coordinates, with timed intake/transfer substeps.
 * Two shots and one pickup, then drive directly from shot 2 to parking.
 * Shooter stays enabled from START through the park path, using the existing closest-net
 * regression and ServoTurret. No start-relative coordinate conversion or extra shot waits.
 */
@Autonomous(name = "Two Tip Red Auto", group = "Biobuzz", preselectTeleOp = "Red Scrimage TeleOp")
public class TwoTipRedAuto extends OpMode {
    protected Alliance alliance() { return Alliance.RED; }
    private Pose fieldPose(Pose red) { return alliance().fromRed(red); }
    static boolean mustCenter(double elapsedS) { return elapsedS >= 29.0; }
    static final double INTAKE_POWER = -0.66;
    static final double TRANSFER_POWER = 1.0;
    static final double DROPDOWN_UP = 0.0;
    static final double DROPDOWN_DOWN = 0.83;
    static final double DROPDOWN_TRAVEL_S = 0.8;
    static final double ARRIVAL_TOLERANCE_IN = 1.5;

    private static final PoseFactory P = PoseFactory.degrees();
    static final Pose START = P.of(57.000, 7.000, -180.000);
    static final Pose PICKUP1 = P.of(9.000, 8.000, 180.000);
    static final Pose SHOT2 = P.of(43.506, 124.572, -215.7853509979435);
    static final Pose PARK = P.of(12.543, 96.896, 180.0);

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
    private final TwoTipRedAutoSequence sequence = new TwoTipRedAutoSequence();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private double dropdownCommand = DROPDOWN_UP;
    private long dropdownLastNs;
    private boolean stopped;
    private boolean turretCentered;

    @Override
    public void init() {
        // Lift first, even before the follower/turret finish initializing.
        dropdownServo = hardwareMap.get(Servo.class, "dropdownServo");
        dropdownServo.setPosition(DROPDOWN_UP);
        dropdownCommand = DROPDOWN_UP;
        hubs = new Hubs(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap), Constants.algorithm());
        follower.holdEnd.set(true);
        follower.setPose(fieldPose(START));
        paths = new Paths(alliance());
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
        shooter = new ScrimageShooter(hardwareMap);
        turret = new ServoTurret(hardwareMap);
        Pose start = fieldPose(START);
        telemetry.addData("Two Tip alliance / start", "%s / (%.1f, %.1f), heading %.0f deg",
                alliance(), start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addLine("Dropdown UP. Shooter starts at START; preload intake at 2 s, transfer at 3 s.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        hubs.clearCache();
        follower.update();
        telemetry.addData("Localization", localizer.status());
        telemetry.addData("Dropdown", "UP (%.2f)", dropdownCommand);
        telemetry.update();
    }

    @Override
    public void start() {
        dropdownServo.setPosition(DROPDOWN_UP);
        dropdownCommand = DROPDOWN_UP;
        dropdownLastNs = System.nanoTime();
        autoTimer.reset();
        sequence.start(0.0);
        follower.hold(fieldPose(START));
        shooter.setEnabled(true);
        // Begin spin-up immediately at START, not after the first waiting phase.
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
        TwoTipRedAutoSequence.Stage previous = sequence.stage();
        sequence.update(autoTimer.seconds(), arrivedAtDriveEndpoint());
        if (sequence.stage() != previous) enterStage();
        if (sequence.stage() == TwoTipRedAutoSequence.Stage.DONE) {
            stop();
            requestOpModeStop();
            return;
        }
        updateTracking();
        applyMechanisms();
        moveDropdown();
        telemetry.addData("Two Tip stage", sequence.stage());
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
        // Pasted paths are already field coordinates. Reject stale Pinpoint samples just as TeleOp does.
        Pose robot = localizer.isReady() ? follower.pose() : null;
        if (robot != null) cell = RedGoalDistance.closestCell(robot, cell, alliance());
        Pose goal = robot != null ? Field.cellAimPoint(alliance(), cell) : null;
        if (!turretCentered) {
            turret.update(robot, goal, false);
            // Existing regression uses red field geometry; blue is its 180-degree rotation.
            shooter.update(robot == null ? null : alliance().fromRed(robot), goal, cell);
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
            case PICKUP1:
                follower.hold(fieldPose(PICKUP1));
                break;
            case DRIVE_SHOT2:
                follower.follow(paths.exitPickup1);
                break;
            case SHOT2:
                follower.hold(fieldPose(SHOT2));
                break;
            case PARK:
                follower.follow(paths.line6);
                break;
            default:
                break;
        }
    }

    private boolean arrivedAtDriveEndpoint() {
        Pose endpoint;
        switch (sequence.stage()) {
            case DRIVE_PICKUP1: endpoint = PICKUP1; break;
            case DRIVE_SHOT2: endpoint = SHOT2; break;
            case PARK: endpoint = PARK; break;
            default: return false;
        }
        if (!localizer.isReady()) return false;
        endpoint = fieldPose(endpoint);
        // Start the wait/intake as soon as the robot reaches the endpoint, without waiting
        // for Pedro's extra heading/velocity settle. A path timeout alone is not arrival.
        return Math.hypot(endpoint.x() - follower.pose().x(), endpoint.y() - follower.pose().y())
                <= ARRIVAL_TOLERANCE_IN;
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

    /** Retained Turtle Tracer paths; parking now starts directly from the shot-2 heading. */
    static final class Paths {
        final Path driveToPickup1, exitPickup1, line6;
        private final Alliance alliance;

        Paths(Alliance alliance) {
            this.alliance = alliance;
            driveToPickup1 = line(
                    point(57.000, 7.000), point(9.000, 8.000)
            ).heading(Interpolator.constant(heading(0)).reverse());
            exitPickup1 = path(
                    line(point(9.000, 8.000), point(17.056, 17.561)).constant(heading(180)),
                    curve(point(17.056, 17.561), point(58.123, 38.732),
                            point(24.898, 137.985), point(43.506, 124.572)).reverseTangent()
            );
            line6 = line(point(43.506, 124.572), point(12.543, 96.896))
                    .linear(heading(-215.7853509979435), heading(180));
        }

        private Pose point(double x, double y) { return alliance.fromRed(P.of(x, y, 0)); }
        private double heading(double degrees) {
            return Math.toRadians(degrees) + (alliance == Alliance.BLUE ? Math.PI : 0);
        }
    }
}
