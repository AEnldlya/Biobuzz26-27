package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * Drive the robot to each RED AUTO position and record it.
 *
 * Tracking is (0, 0, 0) at INIT: place the robot exactly where it starts auto. Every pose is
 * relative to that start: +X = forward (the way the robot faced at the start), +Y = left,
 * heading in degrees from the start heading (CCW positive). RedAuto's coordinate block uses the
 * same start-relative numbers, so the recorded lines paste straight in.
 *
 * Gamepad 1: sticks drive (robot-centric), hold right bumper for slow precise driving,
 *            D-pad up/down choose the position, A records it (and moves to the next),
 *            B clears it, right trigger runs the intake and D-pad right/left lowers/raises the
 *            dropdown (to check a FLOWER pickup spot),
 *            Start resets tracking to (0, 0, 0) - only with the robot back at the start.
 * Gamepad 2: A/X/Y/B corner resets, same as TeleOp Scrimage (converted to start-relative).
 *
 * Telemetry shows the exact lines to paste into RedAuto's coordinate block; each record also
 * saves them to /sdcard/FIRST/RedAutoPoses.txt on the Control Hub and to the robot log.
 */
@TeleOp(name = "Red Auto Pose Finder", group = "Biobuzz")
public class RedAutoPoseFinder extends OpMode {
    private static final String FILE_NAME = "RedAutoPoses.txt";
    private static final double SLOW_SCALE = 0.3;
    private static final double RED_SIDE_MAX_FIELD_X = Field.CENTER - 10.3; // RedAuto G402 check
    private static final Pose ORIGIN = new Pose(0, 0, 0);

    /** Same names and order as RedAuto's coordinate block. */
    private static final String[] NAMES = {
            "preloadShotPose", "flower1EntryPose", "flower1EndPose", "crossingNearPose",
            "crossingFarPose", "farShotPose", "flower2EntryPose", "flower2EndPose",
            "finalShotPose", "parkPose"};
    private static final String[] HINTS = {
            "end of preload shot drive: X -1.5..15, Y -13.5..9",
            "just in front of the red-wall FLOWER",
            "intake at the FLOWER's bottom opening",
            "first point between red wall and HIVE frame",
            "second point, on the far half",
            "end of shot 2 drive: X 117..133.5, Y -13.5..9",
            "just in front of the far-wall FLOWER",
            "intake at the FLOWER's bottom opening",
            "end of shot 3 drive: X 117..133.5, Y -13.5..9",
            "partly in the red LOADING ZONE"};
    /** CELL for the shot poses (null = not a shot). Matches RedAuto defaults. */
    private static final Field.CellSide[] SHOT_CELL = {
            Field.CellSide.AUDIENCE, null, null, null, null, Field.CellSide.FAR,
            null, null, Field.CellSide.FAR, null};

    private Hubs hubs;
    private FieldLocalizer localizer;
    private DcMotor frontLeft, frontRight, backLeft, backRight, intake;
    private static final double DROPDOWN_UP = 0.0;
    private static final double DROPDOWN_DOWN = 0.83;
    private static final double DROPDOWN_TRAVEL_SECONDS = 0.8;
    private Servo dropdown;
    private double dropdownTarget = Double.NaN;
    private double dropdownCommand = Double.NaN;
    private long dropdownLastNs;
    private final Pose[] recorded = new Pose[NAMES.length];
    private int selected = 0;
    private String saveStatus = "Nothing recorded yet";

    @Override
    public void init() {
        hubs = new Hubs(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        localizer.setPose(ORIGIN);
        frontLeft = motor("frontLeftMotor", DcMotorSimple.Direction.FORWARD);
        frontRight = motor("frontRightMotor", DcMotorSimple.Direction.REVERSE);
        backLeft = motor("backLeftMotor", DcMotorSimple.Direction.FORWARD);
        backRight = motor("backRightMotor", DcMotorSimple.Direction.REVERSE);
        intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        intake.setPower(0.0);
        dropdown = hardwareMap.get(Servo.class, "dropdownServo");
    }

    private DcMotor motor(String name, DcMotorSimple.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setPower(0.0);
        return m;
    }

    @Override
    public void init_loop() {
        updateTracking();
        telemetry.addLine("Place the robot exactly at its AUTO start (this is 0, 0, 0). Keep still, then START.");
        addTelemetry();
    }

    @Override
    public void loop() {
        updateTracking();

        double scale = gamepad1.right_bumper ? SLOW_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;
        double strafe = gamepad1.left_stick_x * scale;
        double turn = gamepad1.right_stick_x * scale;
        double fl = forward + strafe + turn, fr = forward - strafe - turn;
        double bl = forward - strafe + turn, br = forward + strafe - turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
        // Same direction/power as TeleOp Scrimage's intake.
        intake.setPower(gamepad1.right_trigger > 0.5 ? -0.66 : 0.0);
        // Dropdown like RedAuto: D-pad right = down (0.83) for a FLOWER pickup, left = up (0.0).
        if (gamepad1.dpadRightWasPressed()) dropdownTarget = DROPDOWN_DOWN;
        if (gamepad1.dpadLeftWasPressed()) dropdownTarget = DROPDOWN_UP;
        moveDropdown();

        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % NAMES.length;
        if (gamepad1.dpadUpWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (gamepad1.bWasPressed()) {
            recorded[selected] = null;
            save();
        }
        if (gamepad1.aWasPressed()) {
            if (localizer.isReady()) {
                recorded[selected] = rounded(localizer.state().pose());
                save();
                selected = Math.min(selected + 1, NAMES.length - 1);
            } else {
                saveStatus = "NOT recorded: tracking not ready (" + localizer.status() + ")";
            }
        }
        addTelemetry();
    }

    @Override
    public void stop() {
        if (frontLeft == null) return;
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
    }

    /** Same sweep as RedAuto / TeleOp Scrimage: full 0 <-> 0.83 in DROPDOWN_TRAVEL_SECONDS. */
    private void moveDropdown() {
        if (Double.isNaN(dropdownTarget)) return;
        long now = System.nanoTime();
        if (Double.isNaN(dropdownCommand)) {
            dropdownCommand = dropdownTarget == DROPDOWN_UP ? DROPDOWN_DOWN : DROPDOWN_UP;
            dropdownLastNs = now;
        }
        double dt = Math.min(0.05, (now - dropdownLastNs) / 1e9);
        dropdownLastNs = now;
        double error = dropdownTarget - dropdownCommand;
        if (error == 0.0) return;
        double maxStep = Math.abs(DROPDOWN_DOWN - DROPDOWN_UP) / DROPDOWN_TRAVEL_SECONDS * dt;
        dropdownCommand = Math.abs(error) <= maxStep ? dropdownTarget
                : dropdownCommand + Math.copySign(maxStep, error);
        dropdown.setPosition(dropdownCommand);
    }

    private void updateTracking() {
        hubs.clearCache();
        localizer.update();
        // Resets go after the read, like RedGoalDistance.
        if (gamepad1.startWasPressed()) localizer.setPose(ORIGIN);
        // Corners are field positions: work them out in field coordinates, then convert back.
        double fieldHeading = Field.redStartToField(localizer.state().pose()).heading();
        if (gamepad2.aWasPressed()) resetToCorner(fieldHeading, false, false);
        if (gamepad2.xWasPressed()) resetToCorner(fieldHeading, false, true);
        if (gamepad2.yWasPressed()) resetToCorner(fieldHeading, true, true);
        if (gamepad2.bWasPressed()) resetToCorner(fieldHeading, true, false);
    }

    private void resetToCorner(double fieldHeading, boolean blueWall, boolean farFromAudience) {
        localizer.setPose(Field.fieldToRedStart(
                RedGoalDistance.cornerPose(fieldHeading, blueWall, farFromAudience)));
    }

    private static double degrees0to360(double radians) {
        double deg = Math.toDegrees(radians) % 360.0;
        return deg < 0 ? deg + 360.0 : deg;
    }

    /** One decimal for X/Y, whole degrees 0..359 for heading, as typed into RedAuto. */
    private static Pose rounded(Pose pose) {
        double deg = Math.round(degrees0to360(pose.heading())) % 360;
        return new Pose(Math.round(pose.x() * 10) / 10.0, Math.round(pose.y() * 10) / 10.0,
                Math.toRadians(deg));
    }

    private static String line(int i, Pose p) {
        return String.format(Locale.US, "private final Pose %-16s = point(%.1f, %.1f, %.0f);",
                NAMES[i], p.x(), p.y(), degrees0to360(p.heading()));
    }

    /** Checks RedAuto's INIT also makes, so problems show up while you are still on the field. */
    private static String warning(int i, Pose relative) {
        Pose p = Field.redStartToField(relative);
        if (p.x() > RED_SIDE_MAX_FIELD_X) return "too close to / past the field center (off the red side)";
        Field.CellSide cell = SHOT_CELL[i];
        if (cell != null) {
            if (!Field.isOnOpeningSide(p, cell)) {
                return cell + " shot must end on the " + (cell == Field.CellSide.FAR ? "far" : "audience")
                        + " half of the field";
            }
            Pose aim = Field.cellAimPoint(Alliance.RED, cell);
            TurretAim.Solution s = TurretAim.solve(p.x(), p.y(), p.heading(), 0, 0, 0, aim.x(), aim.y(),
                    ServoTurretAim.PIVOT_FORWARD_IN, ServoTurretAim.PIVOT_LEFT_IN, 0, 0, null);
            double limit = ServoTurretAim.MAX_ANGLE_DEG - 10.0; // same as RedAuto
            if (s.valid && Math.abs(s.angleDeg) > limit) {
                return String.format(Locale.US, "turret %.0f deg (> %.0f): face the robot more toward the CELL",
                        s.angleDeg, limit);
            }
            String calibration = ScrimageShooter.calibrationProblem(p, cell);
            if (calibration != null) return "outside the shot calibration: " + calibration;
        }
        if (NAMES[i].equals("parkPose") && (p.x() - 7 >= 11 || p.y() + 7 <= 96 || p.y() - 7 >= 120)) {
            return "not in the red LOADING ZONE";
        }
        return null;
    }

    private void save() {
        StringBuilder text = new StringBuilder(
                "// RED AUTO poses from Red Auto Pose Finder, relative to the start (0, 0, 0)\n");
        for (int i = 0; i < NAMES.length; i++) {
            if (recorded[i] != null) text.append(line(i, recorded[i])).append('\n');
        }
        RobotLog.ii("RedAutoPoseFinder", "\n" + text);
        File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
        try (FileWriter writer = new FileWriter(file, false)) {
            writer.write(text.toString());
            saveStatus = "Saved to " + file.getAbsolutePath();
        } catch (IOException e) {
            saveStatus = "Could not save file (" + e.getMessage() + "); copy from telemetry";
        }
    }

    private void addTelemetry() {
        Pose pose = localizer.state().pose();
        Pose field = Field.redStartToField(pose);
        telemetry.addData("Tracking", localizer.status());
        telemetry.addData("NOW from start", "x %.1f   y %.1f   heading %.0f",
                pose.x(), pose.y(), degrees0to360(pose.heading()));
        telemetry.addData("   (field)", "x %.1f   y %.1f   heading %.0f",
                field.x(), field.y(), degrees0to360(field.heading()));
        telemetry.addLine("+X forward, +Y left, heading CCW - all from where the robot started");
        telemetry.addLine();
        telemetry.addData("Selected (dpad)", "%d/%d %s", selected + 1, NAMES.length, NAMES[selected]);
        telemetry.addLine("   " + HINTS[selected]);
        telemetry.addLine("A record | B clear | RB slow | RT intake | Dpad R/L dropdown down/up | Start = (0,0,0)");
        telemetry.addLine("Gamepad 2 corners: A red+audience  X red+far  Y blue+far  B blue+audience");
        telemetry.addLine();
        for (int i = 0; i < NAMES.length; i++) {
            String mark = i == selected ? "> " : "  ";
            if (recorded[i] == null) {
                telemetry.addLine(mark + NAMES[i] + " = (not recorded)");
            } else {
                telemetry.addLine(mark + line(i, recorded[i]));
                String warn = warning(i, recorded[i]);
                if (warn != null) telemetry.addLine("     WARNING: " + warn);
            }
        }
        telemetry.addLine();
        telemetry.addLine(saveStatus);
        telemetry.update();
    }
}
