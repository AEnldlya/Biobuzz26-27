package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * Drive the robot to each RED AUTO position and record it. Tracking starts at Field.RED_START,
 * the same pose RedAuto starts from, so place the robot exactly where it starts auto.
 *
 * Gamepad 1: sticks drive (robot-centric), hold right bumper for slow precise driving,
 *            D-pad up/down choose the position, A records it (and moves to the next),
 *            B clears it, right trigger runs the intake (to check a FLOWER pickup spot),
 *            Start resets tracking to RED_START.
 * Gamepad 2: A/X/Y/B corner resets, same as TeleOp Scrimage.
 *
 * Telemetry shows the exact lines to paste into RedAuto's coordinate block; each record also
 * saves them to /sdcard/FIRST/RedAutoPoses.txt on the Control Hub and to the robot log.
 */
@TeleOp(name = "Red Auto Pose Finder", group = "Biobuzz")
public class RedAutoPoseFinder extends OpMode {
    private static final String FILE_NAME = "RedAutoPoses.txt";
    private static final double SLOW_SCALE = 0.3;
    private static final double RED_SIDE_MAX_X = Field.CENTER - 10.3; // RedAuto G402 check

    /** Same names and order as RedAuto's coordinate block. */
    private static final String[] NAMES = {
            "preloadShotPose", "flower1EntryPose", "flower1EndPose", "crossingNearPose",
            "crossingFarPose", "farShotPose", "flower2EntryPose", "flower2EndPose",
            "finalShotPose", "parkPose"};
    private static final String[] HINTS = {
            "end of the preload shooting drive (Y < 72)",
            "just in front of the red-wall FLOWER",
            "intake at the FLOWER's bottom opening",
            "first point between red wall and HIVE frame",
            "second point, on the far half",
            "end of shot 2 drive (Y > 72 for FAR)",
            "just in front of the far-wall FLOWER",
            "intake at the FLOWER's bottom opening",
            "end of shot 3 drive (Y > 72 for FAR)",
            "partly in red LOADING ZONE (x<18, y 89-127)"};
    /** CELL for the shot poses (null = not a shot). Matches RedAuto defaults. */
    private static final Field.CellSide[] SHOT_CELL = {
            Field.CellSide.AUDIENCE, null, null, null, null, Field.CellSide.FAR,
            null, null, Field.CellSide.FAR, null};

    private Hubs hubs;
    private FieldLocalizer localizer;
    private DcMotor frontLeft, frontRight, backLeft, backRight, intake;
    private final Pose[] recorded = new Pose[NAMES.length];
    private int selected = 0;
    private String saveStatus = "Nothing recorded yet";

    @Override
    public void init() {
        hubs = new Hubs(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        localizer.setPose(Field.startPose(Alliance.RED));
        frontLeft = motor("frontLeftMotor", DcMotorSimple.Direction.FORWARD);
        frontRight = motor("frontRightMotor", DcMotorSimple.Direction.REVERSE);
        backLeft = motor("backLeftMotor", DcMotorSimple.Direction.FORWARD);
        backRight = motor("backRightMotor", DcMotorSimple.Direction.REVERSE);
        intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        intake.setPower(0.0);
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
        telemetry.addLine("Place the robot exactly at its AUTO start, keep it still, then press START.");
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

    private void updateTracking() {
        hubs.clearCache();
        localizer.update();
        // Resets go after the read, like RedGoalDistance.
        if (gamepad1.startWasPressed()) localizer.setPose(Field.startPose(Alliance.RED));
        double heading = localizer.state().pose().heading();
        if (gamepad2.aWasPressed()) localizer.setPose(RedGoalDistance.cornerPose(heading, false, false));
        if (gamepad2.xWasPressed()) localizer.setPose(RedGoalDistance.cornerPose(heading, false, true));
        if (gamepad2.yWasPressed()) localizer.setPose(RedGoalDistance.cornerPose(heading, true, true));
        if (gamepad2.bWasPressed()) localizer.setPose(RedGoalDistance.cornerPose(heading, true, false));
    }

    /** One decimal for X/Y, whole degrees 0..359 for heading, as typed into RedAuto. */
    private static Pose rounded(Pose pose) {
        double deg = Math.round(Math.toDegrees(pose.heading()));
        deg = ((deg % 360) + 360) % 360;
        return new Pose(Math.round(pose.x() * 10) / 10.0, Math.round(pose.y() * 10) / 10.0,
                Math.toRadians(deg));
    }

    private static String line(int i, Pose p) {
        return String.format(Locale.US, "private final Pose %-16s = point(%.1f, %.1f, %.0f);",
                NAMES[i], p.x(), p.y(), (Math.toDegrees(p.heading()) % 360 + 360) % 360);
    }

    /** Checks RedAuto's INIT also makes, so problems show up while you are still on the field. */
    private static String warning(int i, Pose p) {
        if (p.x() > RED_SIDE_MAX_X) return String.format(Locale.US, "X > %.1f: off the red side", RED_SIDE_MAX_X);
        Field.CellSide cell = SHOT_CELL[i];
        if (cell != null) {
            if (!Field.isOnOpeningSide(p, cell)) {
                return cell + " shot needs Y " + (cell == Field.CellSide.FAR ? "> 72" : "< 72");
            }
            Pose aim = Field.cellAimPoint(Alliance.RED, cell);
            TurretAim.Solution s = TurretAim.solve(p.x(), p.y(), p.heading(), 0, 0, 0, aim.x(), aim.y(),
                    Turret.PIVOT_FORWARD_IN, Turret.PIVOT_LEFT_IN, 0, 0, null);
            if (s.valid && Math.abs(s.angleDeg) > 150) {
                return String.format(Locale.US, "turret %.0f deg (> 150): face the robot more toward the CELL", s.angleDeg);
            }
        }
        if (NAMES[i].equals("parkPose") && (p.x() - 7 >= 11 || p.y() + 7 <= 96 || p.y() - 7 >= 120)) {
            return "not in the red LOADING ZONE";
        }
        return null;
    }

    private void save() {
        StringBuilder text = new StringBuilder("// RED AUTO poses from Red Auto Pose Finder\n");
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
        double deg = (Math.toDegrees(pose.heading()) % 360 + 360) % 360;
        telemetry.addData("Tracking", localizer.status());
        telemetry.addData("NOW", "x %.1f   y %.1f   heading %.0f", pose.x(), pose.y(), deg);
        telemetry.addLine();
        telemetry.addData("Selected (dpad)", "%d/%d %s", selected + 1, NAMES.length, NAMES[selected]);
        telemetry.addLine("   " + HINTS[selected]);
        telemetry.addLine("A record | B clear | RB slow | RT intake | Start reset to auto start");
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
