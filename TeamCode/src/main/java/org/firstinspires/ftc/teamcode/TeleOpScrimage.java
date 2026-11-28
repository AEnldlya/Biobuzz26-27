package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Simple robot-centric drive and three-motor control for scrimmages. */
@TeleOp(name = "TeleOp Scrimage", group = "Biobuzz")
public class TeleOpScrimage extends OpMode {
    private static final String SHOOTER_CONTROL_BUILD = "FULL POWER v2 + PIVOT SHOT FIT - 2026-11-22";
    private RedGoalDistance goalDistance;
    private ServoTurret servoTurret;
    private static final double INTAKE_POWER = -1.0;
    private static final double TRANSFER_INTAKE_POWER = 0;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double SHOOTER_TRIM_STEP_RPM = 60.0;
    // Both motors are 6000 RPM with matching external pulley ratios.
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_MAX_POWER = 1.0;
    // goBILDA 5000 bare motor: 7 encoder cycles = 28 quadrature counts/rev.
    // Use raw ticks/s so a geared motor type selected on the Hub cannot scale RPM.
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    // Starting tolerances: tune with measured loaded recovery on this robot.
    private static final double SHOOTER_RPM_TOLERANCE = 100.0;
    private static final double SHOOTER_MATCH_TOLERANCE = 100.0;
    private static final long SHOOTER_SETTLE_NS = 150_000_000L;
    private static final long SHOOTER_NO_FEEDBACK_NS = 800_000_000L;
    // Dropdown endpoints; tune these positions in Biobuzz Motor Control.
    private static final double DROPDOWN_POSITION_A = 0.0; // Gamepad 1 left bumper
    private static final double DROPDOWN_POSITION_B = 0.83; // Gamepad 1 right bumper
    // Time for a full 0 <-> 0.83 move. 0 = command the endpoint DIRECTLY on the bumper press
    // (fastest; the servo's own speed is the only limit). An instant full-travel command stopped
    // at ~45 deg once, likely a servo power/stall problem; if that happens again, try 0.3 here:
    // a short ramp keeps the servo's error (and current draw) small but still finishes < 1 s.
    private static final double DROPDOWN_FULL_TRAVEL_SECONDS = 0.0;

    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;
    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private DcMotorEx shooterMotor;
    private DcMotorEx shooterMotor2;
    private Servo aimServo;
    private Servo dropdownServo;
    private double dropdownPosition;
    private double dropdownTargetPosition;
    private long lastDropdownStepNs;
    private final TeleOpShotRegression shotSettings = new TeleOpShotRegression();
    private double lastAimPosition = Double.NaN;

    private boolean intakeRunning = false;
    private boolean shooterRunning = false;
    private double shooterTargetRpm = 0.0;
    private double shooterTicksPerSecond1 = 0.0;
    private double shooterTicksPerSecond2 = 0.0;
    private double shooterRpm1 = 0.0;
    private double shooterRpm2 = 0.0;
    private long shooterReadySinceNs = 0;
    private long shooterNoFeedbackSinceNs = 0;
    private boolean shooterReady = false;
    private String shooterFault = null;
    private final ShooterHybridController shooterController1 = new ShooterHybridController();
    private final ShooterHybridController shooterController2 = new ShooterHybridController();
    private double shooterPower1 = 0.0;
    private double shooterPower2 = 0.0;
    private double shooterBatteryVolts = 12.0;
    private boolean shooterVoltageValid = false;
    private long shooterVoltageReadNs = 0;

    @Override
    public void init() {
        frontLeftMotor = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "backLeftMotor");
        backRightMotor = hardwareMap.get(DcMotor.class, "backRightMotor");
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "shooterMotor2");
        aimServo = hardwareMap.get(Servo.class, "aimServo");
        dropdownServo = hardwareMap.get(Servo.class, "dropdownServo");
        // Preserve the previous command during INIT; move only on a bumper press.
        dropdownPosition = dropdownServo.getPosition();
        if (!Double.isFinite(dropdownPosition)) dropdownPosition = 0.5;
        dropdownPosition = Math.max(0.0, Math.min(1.0, dropdownPosition));
        dropdownTargetPosition = dropdownPosition;

        // Match the drive motor directions in pedro/Constants.java.
        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        // Preserve the current physical directions: previously -(-0.6) = +0.6.
        // The SDK applies Direction to BOTH velocity commands and encoder readings.
        // Use positive velocity for both; do not negate motor 2 a second time.
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setPower(0.0);
        shooterMotor2.setPower(0.0);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Encoders remain readable in this mode. Our controllers own motor power;
        // do not run the Hub velocity PID on top of feedforward + bang-bang.
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        stopMotors();
        aimServo.setPosition(shotSettings.aimPosition());
        lastAimPosition = shotSettings.aimPosition();
        telemetry.addLine("Sticks: drive; right trigger: intake; left trigger: stop intake/feed");
        telemetry.addData("Shooter controller build", SHOOTER_CONTROL_BUILD);
        telemetry.addLine("Hold A: run transfer immediately at full power, regardless of shooter speed");
        telemetry.addLine("Y toggles shooter; pivot approach sets RPM + aimServo; D-pad right/left trims +/- 60 RPM");
        telemetry.addData("Dropdown presets: LB / RB", "A %.2f / B %.2f",
                DROPDOWN_POSITION_A, DROPDOWN_POSITION_B);
        goalDistance = new RedGoalDistance(hardwareMap);
        servoTurret = new ServoTurret(hardwareMap);
        telemetry.addData("Dropdown connection", dropdownServo.getConnectionInfo());
        addDropdownTelemetry();
        telemetry.addLine("Turret centered at 0.5 / 0.5; START enables nearest-red-cell auto aim. Back pauses.");
        telemetry.addLine("Goal tracking starts at (57, 9), heading 180 deg. Keep still during INIT.");
        telemetry.addLine("Gamepad 1 Start/Menu: reset Pinpoint when parked at that start pose.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Shooter controller build", SHOOTER_CONTROL_BUILD);
        goalDistance.update(gamepad1.startWasPressed());
        updateShotSettings();
        addShotTelemetry();
        addDropdownTelemetry();
        goalDistance.addTelemetry(telemetry);
        servoTurret.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        goalDistance.update(gamepad1.startWasPressed());
        updateShotSettings();
        servoTurret.update(goalDistance, gamepad1.backWasPressed());
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        double frontLeft = forward + strafe + turn;
        double frontRight = forward - strafe - turn;
        double backLeft = forward - strafe + turn;
        double backRight = forward + strafe - turn;
        double scale = Math.max(1.0, Math.max(Math.max(Math.abs(frontLeft), Math.abs(frontRight)),
                Math.max(Math.abs(backLeft), Math.abs(backRight))));
        frontLeftMotor.setPower(frontLeft / scale);
        frontRightMotor.setPower(frontRight / scale);
        backLeftMotor.setPower(backLeft / scale);
        backRightMotor.setPower(backRight / scale);

        updateShooter(System.nanoTime());
        boolean dropdownA = gamepad1.leftBumperWasPressed();
        boolean dropdownB = gamepad1.rightBumperWasPressed();
        if (dropdownA != dropdownB) {
            dropdownTargetPosition = Math.max(0.0, Math.min(1.0,
                    dropdownA ? DROPDOWN_POSITION_A : DROPDOWN_POSITION_B));
        }
        updateDropdownPosition(System.nanoTime());

        // Left trigger takes priority if both triggers are pressed.
        if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
            intakeRunning = false;
            transferMotor.setPower(0);
            intakeMotor.setPower(0);
        } else if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
           intakeMotor.setPower(-0.66);
        }
        updateTransfer();

      //  telemetry.addData("Feed mode", shooting ? "shoot: -1.0 / -1.0"
             //   : intakeRunning ? "intake: -1.0 / -0.2" : "stopped");
        addDropdownTelemetry();
        telemetry.addData("Dropdown presets: LB / RB", "A %.2f / B %.2f",
                DROPDOWN_POSITION_A, DROPDOWN_POSITION_B);
        telemetry.addData("Shooter", shooterRunning ? "ON" : "OFF");
        telemetry.addData("Shooter controller build", SHOOTER_CONTROL_BUILD);
        addShotTelemetry();
        telemetry.addData("Shooter active target RPM", "%.0f", shooterTargetRpm);
        telemetry.addData("Shooter RPM motor 1 / 2", "%.0f / %.0f", shooterRpm1, shooterRpm2);
        telemetry.addData("Shooter encoder ticks/s 1 / 2", "%.0f / %.0f",
                shooterTicksPerSecond1, shooterTicksPerSecond2);
        telemetry.addData("Shooter recovery power limit", "%.0f%%", SHOOTER_MAX_POWER * 100.0);
        telemetry.addData("Shooter RPM difference", "%.0f", Math.abs(shooterRpm1 - shooterRpm2));
        telemetry.addData("Shooter power motor 1 / 2", "%.2f / %.2f", shooterPower1, shooterPower2);
        telemetry.addData("Shooter recovery boost 1 / 2", "%b / %b",
                shooterController1.boosting, shooterController2.boosting);
        telemetry.addData("Shooter battery", "%.2f V%s", shooterBatteryVolts,
                shooterVoltageValid ? "" : " (12 V estimate; voltage sensor unavailable)");
        telemetry.addData("Shooter readiness (informational)", shooterReady ? "READY" : "WAIT / RECOVERING");
        telemetry.addData("Shooter encoder directions", "Both readings should be positive while running");
        if (shooterFault != null) telemetry.addData("Shooter FAULT", shooterFault);
        goalDistance.addTelemetry(telemetry);
        servoTurret.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        stopMotors();
    }

    private void updateShooter(long now) {
        if (gamepad1.dpadRightWasPressed()) shotSettings.adjustRpmTrim(SHOOTER_TRIM_STEP_RPM);
        if (gamepad1.dpadLeftWasPressed()) shotSettings.adjustRpmTrim(-SHOOTER_TRIM_STEP_RPM);
        if (gamepad1.yWasPressed()) {
            shooterRunning = !shooterRunning;
            shooterReadySinceNs = 0;
            shooterNoFeedbackSinceNs = 0;
            // A new deliberate Y press retries a latched feedback fault.
            if (shooterRunning) shooterFault = null;
        }
        double newTarget = shooterRunning ? shotSettings.rpm() : 0.0;
        // Small distance changes must not continually reset the settling timer or boost state.
        if (newTarget == 0.0 || Math.abs(newTarget - shooterTargetRpm) > SHOOTER_RPM_TOLERANCE) {
            shooterReadySinceNs = 0;
            shooterController1.reset();
            shooterController2.reset();
        }
        shooterTargetRpm = newTarget;
        // The no-argument overload returns signed encoder ticks/s, not degrees/s.
        // 1680 ticks/s * 60 / 28 = 3600 motor-shaft RPM on these bare motors.
        shooterTicksPerSecond1 = shooterMotor.getVelocity();
        shooterTicksPerSecond2 = shooterMotor2.getVelocity();
        shooterRpm1 = shooterTicksToRpm(shooterTicksPerSecond1);
        shooterRpm2 = shooterTicksToRpm(shooterTicksPerSecond2);
        if (shooterTargetRpm > 0.0) {
            if (!Double.isFinite(shooterRpm1) || !Double.isFinite(shooterRpm2)) {
                shooterFault = "Invalid encoder reading; check both encoders, then press Y to retry";
            } else if (shooterRpm1 < -100.0 || shooterRpm2 < -100.0) {
                shooterFault = "Encoder direction mismatch; check wiring/directions before retrying";
            } else if (shooterTargetRpm >= 100.0 && (shooterRpm1 < 20.0 || shooterRpm2 < 20.0)) {
                if (shooterNoFeedbackSinceNs == 0) shooterNoFeedbackSinceNs = now;
                if (now - shooterNoFeedbackSinceNs >= SHOOTER_NO_FEEDBACK_NS) {
                    shooterFault = "Missing encoder feedback or stalled motor; check BOTH motors";
                }
            } else {
                shooterNoFeedbackSinceNs = 0;
            }
        } else {
            shooterNoFeedbackSinceNs = 0;
        }
        if (shooterFault != null) {
            shooterRunning = false;
            shooterTargetRpm = 0.0;
        }
        readShooterVoltage(now);
        // Each motor corrects its OWN encoder error against the shared RPM target.
        shooterPower1 = shooterController1.calculate(shooterTargetRpm, shooterRpm1, shooterBatteryVolts);
        shooterPower2 = shooterController2.calculate(shooterTargetRpm, shooterRpm2, shooterBatteryVolts);
        shooterMotor.setPower(shooterPower1);
        shooterMotor2.setPower(shooterPower2);
        boolean atSpeed = shooterTargetRpm > 0.0 && shooterFault == null
                && shooterRpm1 > 0.0 && shooterRpm2 > 0.0
                && Math.abs(shooterRpm1 - shooterTargetRpm) <= SHOOTER_RPM_TOLERANCE
                && Math.abs(shooterRpm2 - shooterTargetRpm) <= SHOOTER_RPM_TOLERANCE
                && Math.abs(shooterRpm1 - shooterRpm2) <= SHOOTER_MATCH_TOLERANCE;
        if (!atSpeed) shooterReadySinceNs = 0;
        else if (shooterReadySinceNs == 0) shooterReadySinceNs = now;
        shooterReady = atSpeed && now - shooterReadySinceNs >= SHOOTER_SETTLE_NS;
    }

    private void updateShotSettings() {
        Pose robot = goalDistance.poseIfReady();
        Pose target = goalDistance.closestRedCellIfReady();
        boolean valid = robot != null && target != null;
        shotSettings.updatePose(valid ? robot.x() : Double.NaN, valid ? robot.y() : Double.NaN,
                valid ? robot.heading() : Double.NaN,
                valid ? target.x() : Double.NaN, valid ? target.y() : Double.NaN,
                valid && target.y() < Field.CENTER);
        double position = shotSettings.aimPosition();
        if (!Double.isFinite(lastAimPosition) || Math.abs(position - lastAimPosition) >= 0.0001) {
            aimServo.setPosition(position);
            lastAimPosition = position;
        }
    }

    private void addShotTelemetry() {
        telemetry.addData("Shot settings", shotSettings.status());
        telemetry.addData("Shot distance used (turret pivot)", "%.2f in", shotSettings.distanceIn());
        telemetry.addData("Shot signed approach (turret pivot)", "%.2f deg", shotSettings.approachDeg());
        telemetry.addData("Shot RPM base / trim / selected", "%.1f / %+.0f / %.1f",
                shotSettings.baseRpm(), shotSettings.rpmTrim(), shotSettings.rpm());
        telemetry.addData("Aim servo command", "%.4f", lastAimPosition);
        if (shotSettings.isLimited()) telemetry.addLine("Shot output at RPM or servo position limit");
    }

    private static double shooterTicksToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    private void readShooterVoltage(long now) {
        if (shooterVoltageReadNs != 0 && now - shooterVoltageReadNs < 250_000_000L) return;
        shooterVoltageReadNs = now;
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double volts = sensor.getVoltage();
            if (Double.isFinite(volts) && volts > 8.0 && volts < 16.0) {
                lowest = Math.min(lowest, volts);
            }
        }
        shooterVoltageValid = Double.isFinite(lowest);
        shooterBatteryVolts = shooterVoltageValid ? lowest : 12.0;
    }

    /** One independent, forward-only voltage-feedforward + bang-bang controller. */
    private static final class ShooterHybridController {
        // Initial estimate from 6000 RPM at 12 V, NOT a measured motor calibration.
        private static final double KV_VOLTS_PER_RPM = 12.0 / SHOOTER_MAX_RPM;
        private static final double FEEDFORWARD_SCALE = 0.95;
        private static final double BOOST_START_ERROR_RPM = 100.0;
        private static final double COAST_OVERSPEED_RPM = 100.0;
        private boolean boosting = false;

        double calculate(double targetRpm, double measuredRpm, double batteryVolts) {
            if (!Double.isFinite(targetRpm) || !Double.isFinite(measuredRpm)
                    || !Double.isFinite(batteryVolts) || targetRpm <= 0.0 || batteryVolts <= 0.0) {
                reset();
                return 0.0;
            }
            double error = targetRpm - measuredRpm;
            // Hysteresis avoids switching boost on every noisy encoder sample.
            if (error > BOOST_START_ERROR_RPM) boosting = true;
            else if (error <= 0.0) boosting = false;

            // Let an overspeed flywheel coast; never brake or reverse it to correct RPM.
            if (measuredRpm > targetRpm + COAST_OVERSPEED_RPM) return 0.0;
            double feedforward = FEEDFORWARD_SCALE * KV_VOLTS_PER_RPM * targetRpm / batteryVolts;
            // RPM is a speed target, not a power limit. Allow full recovery power when
            // below target, then return to voltage-compensated feedforward at target.
            double powerCeiling = SHOOTER_MAX_POWER;
            double output = feedforward
                    + (boosting ? Math.max(0.0, powerCeiling - feedforward) : 0.0);
            return Math.max(0.0, Math.min(powerCeiling, output));
        }

        void reset() { boosting = false; }
    }



    private void updateTransfer() {
        // Manual shoot-anyway control: A feeds regardless of shooter speed or state.
        // The left trigger still overrides A to stop feeding.
        boolean feedRequested = gamepad1.a && gamepad1.left_trigger <= TRIGGER_THRESHOLD;
        transferMotor.setPower(feedRequested ? 1.0 : 0.0);
    }

    private void stopMotors() {
        shooterReady = false;
        shooterTargetRpm = 0.0;
        shooterReadySinceNs = 0;
        shooterNoFeedbackSinceNs = 0;
        shooterController1.reset();
        shooterController2.reset();
        shooterPower1 = 0.0;
        shooterPower2 = 0.0;
        shooterRunning = false;
        frontLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        shooterMotor.setPower(0.0);
        shooterMotor2.setPower(0.0);
    }

    private void updateDropdownPosition(long nowNs) {
        double error = dropdownTargetPosition - dropdownPosition;
        if (Math.abs(error) < 1e-9) {
            lastDropdownStepNs = 0;
            return;
        }
        if (DROPDOWN_FULL_TRAVEL_SECONDS <= 0.0) {
            dropdownPosition = dropdownTargetPosition;
            dropdownServo.setPosition(dropdownPosition);
            return;
        }
        // First step of a move uses one 20 ms tick; later steps use the real loop time (capped).
        double dt = lastDropdownStepNs == 0 ? 0.02
                : Math.min(0.1, Math.max(0.0, (nowNs - lastDropdownStepNs) / 1e9));
        double speed = Math.abs(DROPDOWN_POSITION_B - DROPDOWN_POSITION_A) / DROPDOWN_FULL_TRAVEL_SECONDS;
        double step = speed * dt;
        dropdownPosition = Math.abs(error) <= step ? dropdownTargetPosition
                : dropdownPosition + Math.copySign(step, error);
        dropdownServo.setPosition(dropdownPosition);
        lastDropdownStepNs = nowNs;
    }

    private void addDropdownTelemetry() {
        telemetry.addData("Dropdown control build", DROPDOWN_FULL_TRAVEL_SECONDS <= 0.0
                ? "DIRECT v3" : String.format("RAMP v3: full travel %.2f s", DROPDOWN_FULL_TRAVEL_SECONDS));
        telemetry.addData("Dropdown target / current command", "%.2f / %.2f",
                dropdownTargetPosition, dropdownPosition);
        telemetry.addData("Dropdown servo command", "%.2f", dropdownPosition);
        // SDK command state only; this is not measured physical servo position.
        telemetry.addData("Dropdown selected / SDK command", "%.2f / %.2f",
                dropdownPosition, dropdownServo.getPosition());
        telemetry.addData("Dropdown buttons LB / RB", "%b / %b",
                gamepad1.left_bumper, gamepad1.right_bumper);
        reportDropdownPortConflict("aimServo", aimServo);
    }

    private void reportDropdownPortConflict(String name, Servo other) {
        if (dropdownServo == other || (dropdownServo.getController() == other.getController()
                && dropdownServo.getPortNumber() == other.getPortNumber())) {
            telemetry.addData("DROPDOWN PORT CONFLICT: " + name,
                    "Same controller/port: correct the Robot Controller configuration");
        }
    }

}
