package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.Gamepad;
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
    public int resetCount() { return resetRequests; }
    private final Alliance alliance;
    private final boolean requireReset;
    /** Goal CELL kept between loops (with hysteresis); null until the first valid pose. */
    private Field.CellSide selectedCell;

    public RedGoalDistance(HardwareMap hardwareMap) {
        this(hardwareMap, Alliance.RED, false);
    }

    public RedGoalDistance(HardwareMap hardwareMap, Alliance alliance, boolean requireReset) {
        this.alliance = alliance;
        this.requireReset = requireReset;
        hubs = new Hubs(hardwareMap);
        localizer = Constants.localizer(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        if (!requireReset) localizer.setPose(alliance.fromRed(startingPose()));
        else lastReset = "none: press a position reset to enable tracking";
    }

    public void update() {
        update(false, false);
    }

    /** Button arguments must be new presses, not held-button states. */
    public void update(boolean optionsPressed, boolean sharePressed) {
        hubs.clearCache();
        localizer.update();
        if (optionsPressed || sharePressed) {
            // Options wins simultaneous presses. Both anchors face the same direction as the starting pose.
            boolean farSide = !optionsPressed && sharePressed;
            Pose reset = alliance.fromRed(driverResetPose(farSide));
            // Write after reading so aim/shot code cannot consume the pre-reset sample.
            localizer.setPose(reset);
            resetRequests++;
            lastReset = String.format("%s (%.1f, %.1f), heading %.0f deg",
                    farSide ? "Share" : "Options", reset.x(), reset.y(), Math.toDegrees(reset.heading()));
            selectedCell = null; // pick fresh from the new position
        }
        Pose robot = poseIfReady();
        if (robot != null) selectedCell = closestCell(robot, selectedCell, alliance);
    }

    private Field.CellSide selectedCell(Pose robot) {
        return selectedCell != null ? selectedCell : closestCell(robot, null, alliance);
    }

    /**
     * Robot pushed into the red-wall corner (audience or far), facing the red wall (180 deg):
     * front on the red wall, a side on the end wall. Same footprint as the corner resets.
     */
    static Pose driverResetPose(boolean farSide) {
        return new Pose(HALF_LENGTH_IN, farSide ? Field.SIZE - HALF_WIDTH_IN : HALF_WIDTH_IN,
                startingPose().heading());
    }

    static Pose startingPose() {
        return new Pose(57.0, 7.0, Math.toRadians(180.0));
    }

    // Robot footprint for every wall/corner reset: 14 in wide, 18 in long (measured 2026-12-06),
    // center in the middle. Matches the start (57, 7): side touching the audience wall.
    // Previously the Options/Share resets and the corner resets each assumed a different size,
    // so the same corner gave positions ~2 in apart.
    static final double HALF_WIDTH_IN = 7.0;
    static final double HALF_LENGTH_IN = 9.0;
    private String lastReset = "start (57, 7)";

    /**
     * Re-anchor odometry with the robot pushed SQUARE into a field corner (both bumpers flat on
     * the two walls). The heading snaps to the nearest 90 deg (the walls square the robot up), and
     * the center is placed half a robot from each wall for that heading. Call right after
     * update(), so the write follows the read like the start reset.
     */
    /**
     * Gamepad 2 corner resets, laid out as the field looks from the red drive team
     * (blue wall ahead, audience on the right): A near-right, X near-left, Y far-left, B far-right.
     */
    public void checkCornerResets(Gamepad gamepad) {
        if (gamepad.aWasPressed()) resetToCorner("A red-wall/audience", false, false);
        if (gamepad.xWasPressed()) resetToCorner("X red-wall/far", false, true);
        if (gamepad.yWasPressed()) resetToCorner("Y blue-wall/far", true, true);
        if (gamepad.bWasPressed()) resetToCorner("B blue-wall/audience", true, false);
    }

    public void resetToCorner(String name, boolean blueWall, boolean farFromAudience) {
        // Buttons retain the same driver-relative layout on either alliance.
        Pose canonical = alliance.fromRed(localizer.state().pose());
        Pose corner = alliance.fromRed(cornerPose(canonical.heading(), blueWall, farFromAudience));
        localizer.setPose(corner);
        selectedCell = null; // pick fresh from the new position
        resetRequests++;
        lastReset = String.format("%s corner (%.1f, %.1f), heading %.0f deg",
                name, corner.x(), corner.y(), Math.toDegrees(corner.heading()));
    }

    /** Robot-center pose when pushed square into a corner; heading snapped to the nearest 90. */
    static Pose cornerPose(double headingRad, boolean blueWall, boolean farFromAudience) {
        double quarter = Math.PI / 2.0;
        double snapped = Math.round(headingRad / quarter) * quarter;
        boolean facingX = Math.abs(Math.cos(snapped)) > 0.5;
        double halfX = facingX ? HALF_LENGTH_IN : HALF_WIDTH_IN;
        double halfY = facingX ? HALF_WIDTH_IN : HALF_LENGTH_IN;
        double x = blueWall ? Field.SIZE - halfX : halfX;
        double y = farFromAudience ? Field.SIZE - halfY : halfY;
        return new Pose(x, y, snapped);
    }

    /** Shared pose for distance display and turret aim; never expose stale data as usable. */
    public Pose poseIfReady() {
        return poseAvailable(requireReset, resetRequests, localizer.isReady()) ? localizer.state().pose() : null;
    }

    /** Field velocity (in/s, CCW rad/s) from the same sample as poseIfReady(); null when that is. */
    public Velocity velocityIfReady() {
        return poseIfReady() != null ? localizer.state().velocity() : null;
    }

    static boolean poseAvailable(boolean requireReset, int resets, boolean fresh) {
        return fresh && (!requireReset || resets > 0);
    }

    public Pose closestRedCellIfReady() {
        Pose robot = poseIfReady();
        if (robot == null) return null;
        return Field.cellAimPoint(alliance, selectedCell(robot));
    }

    public double distanceToClosestRedCellIfReady() {
        Pose robot = poseIfReady();
        if (robot == null) return Double.NaN;
        return closestNetDistance(robot, alliance);
    }

    /** Shorter actual net range, without target-switch hysteresis or moving-shot lead. */
    static double closestNetDistance(Pose robot) {
        return closestNetDistance(robot, Alliance.RED);
    }

    static double closestNetDistance(Pose robot, Alliance alliance) {
        if (robot == null || !Double.isFinite(robot.x()) || !Double.isFinite(robot.y())
                || !Double.isFinite(robot.heading())) return Double.NaN;
        return Math.min(distanceFromTurret(robot, Field.cellAimPoint(alliance, Field.CellSide.AUDIENCE)),
                distanceFromTurret(robot, Field.cellAimPoint(alliance, Field.CellSide.FAR)));
    }

    static Field.CellSide closestRedCell(Pose robot) {
        return closestRedCell(robot, null);
    }

    /**
     * The other CELL must be this much closer before the target switches. Without it, odometry
     * noise near the field midline flipped the goal every few loops and swung the turret tens
     * of degrees back and forth.
     */
    public static double CELL_SWITCH_MARGIN_IN = 6.0;

    /** Closest red CELL, keeping {@code current} unless the other is clearly closer. */
    static Field.CellSide closestRedCell(Pose robot, Field.CellSide current) {
        return closestCell(robot, current, Alliance.RED);
    }

    static Field.CellSide closestCell(Pose robot, Field.CellSide current, Alliance alliance) {
        Pose audience = Field.cellAimPoint(alliance, Field.CellSide.AUDIENCE);
        Pose far = Field.cellAimPoint(alliance, Field.CellSide.FAR);
        double audienceDistance = distanceFromTurret(robot, audience);
        double farDistance = distanceFromTurret(robot, far);
        if (current == Field.CellSide.AUDIENCE) {
            return farDistance < audienceDistance - CELL_SWITCH_MARGIN_IN
                    ? Field.CellSide.FAR : Field.CellSide.AUDIENCE;
        }
        if (current == Field.CellSide.FAR) {
            return audienceDistance < farDistance - CELL_SWITCH_MARGIN_IN
                    ? Field.CellSide.AUDIENCE : Field.CellSide.FAR;
        }
        return audienceDistance <= farDistance ? Field.CellSide.AUDIENCE : Field.CellSide.FAR;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Alliance", alliance);
        telemetry.addLine(alliance == Alliance.RED
                ? "Options: (9, 7); Share: (9, 137), heading 180 deg. Stop before resetting."
                : "Options: (135, 137); Share: (135, 7), heading 0 deg. Stop before resetting.");
        telemetry.addLine("Gamepad 2 corner resets (push robot square into the corner first):");
        telemetry.addLine(alliance == Alliance.RED
                ? "  A red wall+audience | X red wall+far | Y blue wall+far | B blue wall+audience"
                : "  A blue wall+far | X blue wall+audience | Y red wall+audience | B red wall+far");
        telemetry.addData("Position resets / last", "%d / %s", resetRequests, lastReset);
        telemetry.addData("Goal tracking", localizer.status());
        localizer.addTelemetry(telemetry);
        if (poseIfReady() == null) {
            telemetry.addData("Closest cell distance", "Unavailable: reset position, then wait for fresh Pinpoint data");
            return;
        }
        Pose robot = localizer.state().pose();
        telemetry.addData("Pinpoint raw pod counts X / Y", "%d / %d",
                pinpoint.getEncoderX(), pinpoint.getEncoderY());
        Pose audience = Field.cellAimPoint(alliance, Field.CellSide.AUDIENCE);
        Pose far = Field.cellAimPoint(alliance, Field.CellSide.FAR);
        double audienceDistance = distanceFromTurret(robot, audience);
        double farDistance = distanceFromTurret(robot, far);
        boolean audienceClosest = audienceDistance <= farDistance;
        telemetry.addData("Robot field position", "X %.2f, Y %.2f in; heading %.1f deg",
                robot.x(), robot.y(), Math.toDegrees(robot.heading()));
        telemetry.addData("Closest alliance cell", audienceClosest ? "AUDIENCE" : "FAR");
        telemetry.addData("Selected turret cell", selectedCell(robot));
        telemetry.addData("Closest alliance cell distance", "%.2f in from turret pivot",
                audienceClosest ? audienceDistance : farDistance);
        telemetry.addData("Alliance audience / far distance", "%.2f / %.2f in", audienceDistance, farDistance);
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
