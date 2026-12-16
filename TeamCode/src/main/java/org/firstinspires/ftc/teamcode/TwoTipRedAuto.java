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
 * Turtle Tracer paths in FIELD coordinates, with timed intake/transfer substeps.
 * Complete Turtle Tracer route: three shots, two pickups, then parking.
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
    static final double PICKUP_TOLERANCE_IN = 1.5;

    /** Red pickup arrival ignores heading/velocity settling inside the requested X/Y box. */
    static boolean pickupReached(Alliance alliance, TwoTipRedAutoSequence.Stage stage,
                                 Pose robot, boolean fresh) {
        if (alliance != Alliance.RED || !fresh || !FieldLocalizer.isFinite(robot)) return false;
        Pose target;
        if (stage == TwoTipRedAutoSequence.Stage.DRIVE_PICKUP1_APPROACH) target = PICKUP1;
        else if (stage == TwoTipRedAutoSequence.Stage.DRIVE_PICKUP2) target = PICKUP2;
        else return false;
        return Math.abs(robot.x() - target.x()) <= PICKUP_TOLERANCE_IN
                && Math.abs(robot.y() - target.y()) <= PICKUP_TOLERANCE_IN;
    }

    private static final PoseFactory P = PoseFactory.degrees();
    static final Pose START = P.of(57.000, 7.000, -180.000);
    static final Pose PICKUP1 = P.of(9.000, 8.000, 180.000);
    // Hold each endpoint at the heading supplied by its tangent/reverse-tangent path.
    static final Pose SHOT2 = P.of(38.333, 123.949,
            Math.toDegrees(Math.atan2(123.949 - 116.986, 38.333 - 19.723)));
    static final Pose PICKUP2 = P.of(48.144, 128.974,
            Math.toDegrees(Math.atan2(141.000 - 128.974, 48.333 - 48.144)));
    static final Pose SHOT3 = P.of(38.333, 127.600,
            Math.toDegrees(Math.atan2(140.667 - 127.600, 48.333 - 38.333)));
    static final Pose PARK = P.of(10.667, 99.000,
            Math.toDegrees(Math.atan2(99.000 - 127.600, 10.667 - 38.333)) + 180.0);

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
    private TwoTipRedAutoSequence sequence;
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
        sequence = new TwoTipRedAutoSequence(alliance() == Alliance.RED);
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
        shooter = new ScrimageShooter(hardwareMap);
        turret = new ServoTurret(hardwareMap);
        Pose start = fieldPose(START);
        telemetry.addData("Two Tip alliance / start", "%s / (%.1f, %.1f), heading %.0f deg",
                alliance(), start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addLine("Dropdown UP. Preload: spin-up 2 s, intake at 2 s, transfer at 2.5 s; depart after 3 s.");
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
        double nowS = autoTimer.seconds();
        boolean pickupArrived = pickupReached(alliance(), previous, follower.pose(), localizer.isReady());
        if (pickupArrived && follower.isBusy()) {
            follower.stop();
            follower.drivetrain.stop();
            // Stay at the accepted position instead of chasing the exact pickup coordinate.
            follower.hold(follower.pose());
        }
        sequence.update(nowS, pickupArrived || !follower.isBusy());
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
            case DRIVE_PICKUP1_APPROACH:
                follower.follow(paths.driveToPickup1);
                break;
            case DRIVE_PICKUP1:
                follower.follow(paths.line2);
                break;
            case DRIVE_SHOT2:
                follower.follow(paths.exitPickup1);
                break;
            case DRIVE_PICKUP2:
                follower.follow(paths.pathToPickup3);
                break;
            case DRIVE_SHOT3:
                follower.follow(paths.pathToShoot3);
                break;
            case PARK:
                follower.follow(paths.park);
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

    /** Red uses the newest export; blue retains its previous geometry and separate pickup legs. */
    static final class Paths {
        final Path driveToPickup1, line2, exitPickup1, pathToPickup3, pathToShoot3, park;
        private final Alliance alliance;

        Paths(Alliance alliance) {
            this.alliance = alliance;
            Path approach = line(point(57.000, 7.000), point(30.333, 8.000))
                    .constant(heading(180));
            line2 = line(point(30.333, 8.000), point(9.000, 8.000)).tangent();
            boolean latestRed = alliance == Alliance.RED;
            driveToPickup1 = latestRed ? path(approach, line2) : approach;
            double shot2Y = latestRed ? 123.949 : 125.933;
            double pickup2Y = latestRed ? PICKUP2.y() : 127.600;
            double shot3Y = latestRed ? 127.600 : 125.933;
            double shot2ControlX = latestRed ? 19.723 : 25.723;
            exitPickup1 = path(
                    line(point(9.000, 8.000), point(17.056, 17.561)).constant(heading(180)),
                    curve(point(17.056, 17.561), point(58.123, 38.732),
                            point(shot2ControlX, 116.986), point(38.333, shot2Y)).tangent()
            );
            pathToPickup3 = curve(point(38.333, shot2Y), point(47.000, 115.000),
                    point(48.144, pickup2Y))
                    .facingPoint(point(48.333, 141.000))
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(10.0));
            pathToShoot3 = curve(point(48.144, pickup2Y), point(46.733, 115.000),
                    point(38.333, shot3Y))
                    .facingPoint(point(48.333, 140.667))
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(9.0));
            park = line(point(38.333, shot3Y), point(10.667, 99.000)).reverseTangent();
        }

        private Pose point(double x, double y) { return alliance.fromRed(P.of(x, y, 0)); }
        private double heading(double degrees) {
            return Math.toRadians(degrees) + (alliance == Alliance.BLUE ? Math.PI : 0);
        }
    }
}
