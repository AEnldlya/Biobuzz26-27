package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Shared field tracking with a driver-requested reset at the measured starting pose. */
public final class RedGoalDistance {
    private final Hubs hubs;
    private final FieldLocalizer localizer;
    private final GoBildaPinpointDriver pinpoint;
    private int resetRequests;

    public RedGoalDistance(HardwareMap hardwareMap) {
        hubs = new Hubs(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        localizer.setPose(startingPose());
    }

    public void update() {
        update(false);
    }

    /** resetPressed must be a new button press, not the held-button state. */
    public void update(boolean resetPressed) {
        hubs.clearCache();
        localizer.update();
        if (resetPressed) {
            // Write after the read so aim/shot code cannot consume the pre-reset sample.
            // setPose changes X/Y/heading; it does not recalibrate the IMU.
            localizer.setPose(startingPose());
            resetRequests++;
        }
    }

    static Pose startingPose() {
        return new Pose(57.0, 9.0, Math.toRadians(180.0));
    }

    /** Shared pose for distance display and turret aim; never expose stale data as usable. */
    public Pose poseIfReady() {
        return localizer.isReady() ? localizer.state().pose() : null;
    }

    public Pose closestRedCellIfReady() {
        Pose robot = poseIfReady();
        if (robot == null) return null;
        return Field.cellAimPoint(Alliance.RED, closestRedCell(robot));
    }

    public double distanceToClosestRedCellIfReady() {
        Pose robot = poseIfReady();
        if (robot == null) return Double.NaN;
        return distanceFromTurret(robot, Field.cellAimPoint(Alliance.RED, closestRedCell(robot)));
    }

    static Field.CellSide closestRedCell(Pose robot) {
        Pose audience = Field.cellAimPoint(Alliance.RED, Field.CellSide.AUDIENCE);
        Pose far = Field.cellAimPoint(Alliance.RED, Field.CellSide.FAR);
        return distanceFromTurret(robot, audience) <= distanceFromTurret(robot, far)
                ? Field.CellSide.AUDIENCE : Field.CellSide.FAR;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("Gamepad 1 Start/Menu: reset at (57, 9) in, facing 180 deg. Stop moving first.");
        telemetry.addData("Start-position reset requests", resetRequests);
        telemetry.addData("Goal tracking", localizer.status());
        localizer.addTelemetry(telemetry);
        if (!localizer.isReady()) {
            telemetry.addData("Closest red cell distance", "Unavailable: waiting for valid Pinpoint position");
            return;
        }
        Pose robot = localizer.state().pose();
        telemetry.addData("Pinpoint raw pod counts X / Y", "%d / %d",
                pinpoint.getEncoderX(), pinpoint.getEncoderY());
        Pose audience = Field.cellAimPoint(Alliance.RED, Field.CellSide.AUDIENCE);
        Pose far = Field.cellAimPoint(Alliance.RED, Field.CellSide.FAR);
        double audienceDistance = distanceFromTurret(robot, audience);
        double farDistance = distanceFromTurret(robot, far);
        boolean audienceClosest = closestRedCell(robot) == Field.CellSide.AUDIENCE;
        telemetry.addData("Robot field position", "X %.2f, Y %.2f in; heading %.1f deg",
                robot.x(), robot.y(), Math.toDegrees(robot.heading()));
        telemetry.addData("Closest red cell", audienceClosest ? "AUDIENCE" : "FAR");
        telemetry.addData("Closest red cell distance", "%.2f in from turret pivot",
                audienceClosest ? audienceDistance : farDistance);
        telemetry.addData("Red audience / far distance", "%.2f / %.2f in", audienceDistance, farDistance);
        telemetry.addLine("Horizontal turret-pivot distance to approximate aim points; closest does not mean open.");
    }

    static double distanceFromTurret(Pose robot, Pose target) {
        return Math.hypot(target.x() - ServoTurretAim.pivotX(robot.x(), robot.heading()),
                target.y() - ServoTurretAim.pivotY(robot.y(), robot.heading()));
    }

    static double distance(Pose robot, Pose target) {
        return Math.hypot(target.x() - robot.x(), target.y() - robot.y());
    }
}
