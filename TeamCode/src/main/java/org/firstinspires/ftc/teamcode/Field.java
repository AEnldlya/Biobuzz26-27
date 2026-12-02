package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/**
 * BIOBUZZ field geometry in Pedro coordinates (inches, radians), from Competition Manual V1
 * section 9.
 *
 * Looking at the field from the audience: (0, 0) is the bottom-left corner, the red ALLIANCE
 * wall is x = 0 and the audience wall is y = 0. Heading 0 faces +x (toward the blue wall) and
 * increases counter-clockwise.
 *
 * The HIVE structure sits at field center. Each alliance's HIVE tips about a pivot so one of its
 * two CELLS faces up; that upward CELL is what the turret aims at.
 */
public final class Field {
    public static final double SIZE = 144.0;
    public static final double CENTER = SIZE / 2.0;

    /** Which end of a HIVE has its CELL tipped up. */
    public enum CellSide {
        AUDIENCE,
        FAR;

        public CellSide flipped() {
            return this == AUDIENCE ? FAR : AUDIENCE;
        }
    }

    // HIVE centerlines are 25.5 in apart (Figure 9-10); the red HIVE is on the red side
    public static double HIVE_HALF_SPACING = 25.5 / 2.0;
    // aim point distance from the pivot line toward the upward CELL; tipped 30 deg, the CELL
    // center is ~13.4 in out and its opening face ~18.6 in out
    public static double CELL_AIM_OFFSET = 15.0;
    // the upward CELL opening spans 53.5 to 65.6 in above the TILES
    public static final double CELL_OPENING_HEIGHT_IN = 59.5;

    // Red start: robot CENTER (the Pinpoint offsets are measured from the center). G304: fully on
    // the red side (x < 72), TOUCHING a perimeter wall, not in the LOADING ZONE or a FLOWER.
    // The robot is 15 in long, so facing +Y with its back on the audience wall the center is
    // y = 7.5 (y = 9 left a 1.5 in gap = not touching). x = 48 is ~48 in from the red CELL.
    // Now the SAME start TeleOp Scrimage tracks from (RedGoalDistance.startingPose): (57, 7),
    // facing 180 deg (toward the red wall), ~50 in from the red audience CELL. RED AUTO starts
    // here, so its start-relative path converts to the field for turret tracking.
    public static Pose RED_START = new Pose(57, 7, Math.toRadians(180));

    private Field() {
    }

    /** Figure 10-2: red starts with its audience-side CELL up, blue with its far-side CELL up. */
    public static CellSide startingUpCell(Alliance alliance) {
        return alliance == Alliance.RED ? CellSide.AUDIENCE : CellSide.FAR;
    }

    public static Pose startPose(Alliance alliance) {
        return alliance.fromRed(RED_START);
    }

    /**
     * Start-relative pose -> field pose. Start-relative means the robot was (0, 0, 0) where it
     * started (RED_START): +X = the robot's forward at the start, +Y = its left at the start,
     * heading 0 = facing the way it faced at the start (CCW positive). This is what the
     * Red Auto Pose Finder records and what RedAuto's coordinate block uses.
     */
    public static Pose redStartToField(Pose relative) {
        double h0 = RED_START.heading();
        double c = Math.cos(h0), s = Math.sin(h0);
        return new Pose(RED_START.x() + c * relative.x() - s * relative.y(),
                RED_START.y() + s * relative.x() + c * relative.y(),
                h0 + relative.heading());
    }

    /** Field pose -> start-relative pose (inverse of redStartToField). */
    public static Pose fieldToRedStart(Pose field) {
        double h0 = RED_START.heading();
        double c = Math.cos(h0), s = Math.sin(h0);
        double dx = field.x() - RED_START.x(), dy = field.y() - RED_START.y();
        return new Pose(c * dx + s * dy, -s * dx + c * dy, field.heading() - h0);
    }

    public static Pose cellAimPoint(Alliance alliance, CellSide upCell) {
        double x = alliance == Alliance.RED ? CENTER - HIVE_HALF_SPACING : CENTER + HIVE_HALF_SPACING;
        double y = upCell == CellSide.FAR ? CENTER + CELL_AIM_OFFSET : CENTER - CELL_AIM_OFFSET;
        return new Pose(x, y);
    }

    /**
     * The upward CELL opens away from the HIVE center, so shots only go in from that side.
     * Launching into the outside of a CELL is a G417 violation.
     */
    public static boolean isOnOpeningSide(Pose robot, CellSide upCell) {
        return upCell == CellSide.FAR ? robot.y() > CENTER : robot.y() < CENTER;
    }
}
