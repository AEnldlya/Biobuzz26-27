package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/** Gamepad 1 mechanism testing with encoder-controlled shooter RPM and adjustable aim. */
@TeleOp(name = "Biobuzz Motor Control", group = "Biobuzz")
public class BiobuzzMotorControl extends OpMode {
    private RedGoalDistance goalDistance;
    private ServoTurret servoTurret;
    // goBILDA bare 6000 RPM motors: 7 encoder cycles = 28 quadrature ticks per revolution.
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final int MAX_SHOOTER_RPM = 6000;
    private static final double TRIGGER_DEADZONE = 0.05;
    private static final double BLOCKER_STEP = 0.1;
    private static final double STICK_THRESHOLD = 0.5;
    private static final long BLOCKER_STEP_INTERVAL_NS = 250_000_000L;
    private static final double AIM_STEP = 0.01;
    private static final long AIM_STEP_INTERVAL_NS = 200_000_000L;
    private static final double DROPDOWN_STEP = 0.01;
    private static final long DROPDOWN_STEP_INTERVAL_NS = 200_000_000L;
    private static final long ENCODER_TIMEOUT_NS = 1_000_000_000L;
    // Axon servos default to a 355 degree range across positions 0.0 to 1.0.
    private static final double AXON_RANGE_DEGREES = 355.0;
    private static final double AXON_MAX_DEGREES = 160.0;
    private static final double AXON_STEP_DEGREES = 10.0;

    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private DcMotorEx shooterMotor;
    private DcMotorEx shooterMotor2;
    private Servo blockServo;
    private Servo rotateServo2;
    private Servo aimServo;
    private Servo dropdownServo;
    private double feedPower = 0.0;
    private int shooterRpm = 3600;
    private boolean previousLeftStickButton;
    private boolean previousRightStickButton;
    private long noEncoderSinceNs;
    private boolean encoderFault;
    private double blockerPosition = 0.45;
    private int blockerStickDirection = 0;
    private long lastBlockerStepNs = 0;
    private double rotateServo2Degrees = 0.0;
    private double aimPosition;
    private int aimStickDirection;
    private long lastAimStepNs;
    private double dropdownPosition;
    private int dropdownStickDirection;
    private long lastDropdownStepNs;

    @Override
    public void init() {
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor2 = hardwareMap.get(DcMotorEx.class, "shooterMotor2");
        blockServo = hardwareMap.get(Servo.class, "blockServo");
        rotateServo2 = hardwareMap.get(Servo.class, "rotateServo2");
        aimServo = hardwareMap.get(Servo.class, "aimServo");
        dropdownServo = hardwareMap.get(Servo.class, "dropdownServo");
        // Read the last command without moving the dropdown during INIT.
        dropdownPosition = dropdownServo.getPosition();
        if (!Double.isFinite(dropdownPosition)) dropdownPosition = 0.5;
        dropdownPosition = Math.max(0.0, Math.min(1.0, dropdownPosition));
        // Keep the last commanded aim position until the driver adjusts it.
        aimPosition = aimServo.getPosition();
        if (Double.isNaN(aimPosition) || Double.isInfinite(aimPosition)) {
            aimPosition = 0.5;
        }
        aimPosition = Math.max(0.0, Math.min(1.0, aimPosition));

        // Preserve this OpMode's opposing motor directions; both get the same RPM target.
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        shooterMotor.setPower(0.0);
        shooterMotor2.setPower(0.0);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setVelocity(0.0);
        shooterMotor2.setVelocity(0.0);
        blockServo.setPosition(blockerPosition);
        setRotateServo2Degrees(0.0);

        telemetry.addLine("Gamepad 1: A/B/X select feed forward/stop/reverse; Y applies transfer");
        telemetry.addLine("Hold right/left trigger: shooter forward/reverse; release: stop");
        telemetry.addLine("D-pad up/down: +/- 100 RPM; right/left: +/- 10 RPM");
        telemetry.addLine("Click right/left stick: +/- 1 RPM (one step per press)");
        telemetry.addLine("Hold left stick up/down: aimServo +/- 0.01 per step");
        telemetry.addLine("Hold left stick right/left: dropdownServo +/- 0.01 per step");
        telemetry.addData("Dropdown servo command (0 to 1)", "%.2f", dropdownPosition);
        telemetry.addLine("Hold right stick up/down: blocker servo +/- 0.1 per step");
        telemetry.addLine("Right/left bumper: rotateServo2 +/- 10 degrees (0 to 160)");
        goalDistance = new RedGoalDistance(hardwareMap);
        servoTurret = new ServoTurret(hardwareMap);
        telemetry.addLine("Turret centered at 0.5 / 0.5; START enables nearest-red-cell auto aim. Gamepad 2 Share pauses.");
        telemetry.addLine("Goal tracking starts at (57, 7), heading 180 deg. Keep still during INIT.");
        telemetry.addLine("Gamepad 1 Options: reset (9, 7); Share: reset (9, 137). Both set heading 180 deg.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        goalDistance.update(gamepad1.startWasPressed(), gamepad1.backWasPressed());
        goalDistance.checkCornerResets(gamepad2);
        telemetry.addData("Dropdown servo command (0 to 1)", "%.2f", dropdownPosition);
        goalDistance.addTelemetry(telemetry);
        servoTurret.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        goalDistance.update(gamepad1.startWasPressed(), gamepad1.backWasPressed());
        goalDistance.checkCornerResets(gamepad2);
        servoTurret.update(goalDistance, gamepad2.backWasPressed());
        // Keep the last selected feed direction until another button is pressed.
        if (gamepad1.b) {
            feedPower = 0.0;
        } else if (gamepad1.a) {
            feedPower = 0.66;
        } else if (gamepad1.x) {
            feedPower = -0.66;
        }
        intakeMotor.setPower(feedPower);

        if(gamepad1.y) {
            transferMotor.setPower(-feedPower);
        }

        int rpmChange = 0;
        if (gamepad1.dpadUpWasPressed()) rpmChange += 100;
        if (gamepad1.dpadDownWasPressed()) rpmChange -= 100;
        if (gamepad1.dpadRightWasPressed()) rpmChange += 10;
        if (gamepad1.dpadLeftWasPressed()) rpmChange -= 10;
        if (gamepad1.right_stick_button && !previousRightStickButton) rpmChange += 1;
        if (gamepad1.left_stick_button && !previousLeftStickButton) rpmChange -= 1;
        previousRightStickButton = gamepad1.right_stick_button;
        previousLeftStickButton = gamepad1.left_stick_button;
        shooterRpm = Math.max(0, Math.min(MAX_SHOOTER_RPM, shooterRpm + rpmChange));

        boolean forward = gamepad1.right_trigger > TRIGGER_DEADZONE;
        boolean reverse = gamepad1.left_trigger > TRIGGER_DEADZONE;
        // Releasing both triggers, or pressing both, stops the shooter.
        double targetRpm = forward == reverse ? 0.0 : (forward ? shooterRpm : -shooterRpm);
        long nowNs = System.nanoTime();
        double rpm1 = shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        double rpm2 = shooterMotor2.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        // A disconnected encoder must not leave the hub demanding full power indefinitely.
        if (!forward && !reverse) {
            encoderFault = false;
            noEncoderSinceNs = 0;
        } else if (Math.abs(targetRpm) >= 300 && (Math.abs(rpm1) < 10 || Math.abs(rpm2) < 10)) {
            if (noEncoderSinceNs == 0) noEncoderSinceNs = nowNs;
            if (nowNs - noEncoderSinceNs >= ENCODER_TIMEOUT_NS) encoderFault = true;
        } else {
            noEncoderSinceNs = 0;
        }
        if (encoderFault) targetRpm = 0.0;
        // Raw ticks/s avoids incorrect RPM scaling from a mismatched configured motor type.
        double targetTicksPerSecond = targetRpm * SHOOTER_TICKS_PER_REV / 60.0;
        shooterMotor.setVelocity(targetTicksPerSecond);
        shooterMotor2.setVelocity(targetTicksPerSecond);
        if (targetRpm == 0.0) {
            shooterMotor.setPower(0.0);
            shooterMotor2.setPower(0.0);
        }

        double rightStickY = gamepad1.right_stick_y;
        // Up is negative on the gamepad axis, so up increases servo position.
        int stickDirection = rightStickY < -STICK_THRESHOLD ? 1
                : rightStickY > STICK_THRESHOLD ? -1 : 0;
        if (stickDirection != 0 && (stickDirection != blockerStickDirection
                || nowNs - lastBlockerStepNs >= BLOCKER_STEP_INTERVAL_NS)) {
            blockerPosition = Math.max(0.0, Math.min(1.0,
                    blockerPosition + stickDirection * BLOCKER_STEP));
            blockServo.setPosition(blockerPosition);
            lastBlockerStepNs = nowNs;
        }
        blockerStickDirection = stickDirection;

        int aimDirection = gamepad1.left_stick_y < -STICK_THRESHOLD ? 1
                : gamepad1.left_stick_y > STICK_THRESHOLD ? -1 : 0;
        if (aimDirection != 0 && (aimDirection != aimStickDirection
                || nowNs - lastAimStepNs >= AIM_STEP_INTERVAL_NS)) {
            aimPosition = Math.max(0.0, Math.min(1.0, aimPosition + aimDirection * AIM_STEP));
            aimServo.setPosition(aimPosition);
            lastAimStepNs = nowNs;
        }
        aimStickDirection = aimDirection;

        int dropdownDirection = gamepad1.left_stick_x > STICK_THRESHOLD ? 1
                : gamepad1.left_stick_x < -STICK_THRESHOLD ? -1 : 0;
        if (dropdownDirection != 0 && (dropdownDirection != dropdownStickDirection
                || nowNs - lastDropdownStepNs >= DROPDOWN_STEP_INTERVAL_NS)) {
            dropdownPosition = Math.max(0.0, Math.min(1.0,
                    dropdownPosition + dropdownDirection * DROPDOWN_STEP));
            dropdownServo.setPosition(dropdownPosition);
            lastDropdownStepNs = nowNs;
        }
        dropdownStickDirection = dropdownDirection;

        if (gamepad1.rightBumperWasPressed()) {
            setRotateServo2Degrees(rotateServo2Degrees + AXON_STEP_DEGREES);
        }
        if (gamepad1.leftBumperWasPressed()) {
            setRotateServo2Degrees(rotateServo2Degrees - AXON_STEP_DEGREES);
        }

        telemetry.addData("Intake + transfer power", "%.1f", feedPower);
        telemetry.addData("Shooter selected RPM", shooterRpm);
        telemetry.addData("Shooter target RPM", "%.0f", targetRpm);
        telemetry.addData("Shooter 1 / 2 measured RPM", "%.0f / %.0f", rpm1, rpm2);
        telemetry.addData("Shooter speed difference RPM", "%.0f", Math.abs(rpm1) - Math.abs(rpm2));
        telemetry.addData("Encoder status", encoderFault
                ? "STOPPED: check both encoders; release triggers to reset" : "Monitoring");
        telemetry.addData("Aim servo position (0 to 1)", "%.2f", aimPosition);
        telemetry.addData("Dropdown servo command (0 to 1)", "%.2f", dropdownPosition);
        telemetry.addLine("RPM: D-pad up/down 100, right/left 10, stick clicks right/left 1");
        telemetry.addLine("Aim: left stick up/down; blocker: right stick; rotation: bumpers");
        telemetry.addLine("Dropdown: left stick right/left (+/- 0.01)");
        telemetry.addData("Blocker servo position", "%.2f", blockerPosition);
        telemetry.addData("Rotate servo 2 degrees", "%.0f", rotateServo2Degrees);
        goalDistance.addTelemetry(telemetry);
        servoTurret.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (servoTurret != null) servoTurret.stop();
        intakeMotor.setPower(0.0);
        transferMotor.setPower(0.0);
        shooterMotor.setVelocity(0.0);
        shooterMotor2.setVelocity(0.0);
        shooterMotor.setPower(0.0);
        shooterMotor2.setPower(0.0);
    }

    /** Moves the Axon servo to an angle, clamped so it never goes past AXON_MAX_DEGREES. */
    private void setRotateServo2Degrees(double degrees) {
        rotateServo2Degrees = Math.max(0.0, Math.min(AXON_MAX_DEGREES, degrees));
        rotateServo2.setPosition(rotateServo2Degrees / AXON_RANGE_DEGREES);
    }
}
