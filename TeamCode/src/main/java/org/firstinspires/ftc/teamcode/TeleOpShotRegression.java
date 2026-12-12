package org.firstinspires.ftc.teamcode;

/**
 * Five photo-paired shots, 2026-12-06. See SHOT_REGRESSION.md for data and validation.
 * Horizontal turret-pivot range in inches selects RPM and hood independently.
 * RPM is a monotone quadratic anchored at the shortest measurement; hood is linear.
 * Extrapolate using actual distance outside the measured range, with hardware output limits.
 */
public final class TeleOpShotRegression {
    public static final double MIN_DISTANCE_IN = 34.67;
    public static final double MAX_DISTANCE_IN = 51.0;
    public static final double SPEED_CAP_DISTANCE_IN = 80.0;
    public static final double RPM_OFFSET = -50.0;
    public static final double MIN_AIM = 0.0;
    public static final double MAX_AIM = 1.0;
    public static final double RPM_R_SQUARED = 0.9402033924440396;
    public static final double AIM_R_SQUARED = 0.9571383071150475;
    private static final double RPM_INTERCEPT = 3019.497147290056;
    private static final double RPM_QUADRATIC = 0.4592580508257842;
    private static final double AIM_INTERCEPT = 1.239722790872492;
    private static final double AIM_SLOPE = -0.008021995851557185;
    private static final double MAX_RPM = 6000.0;
    // Photographed starting-wall preset until fresh localization arrives.
    public static final double NOMINAL_RPM = 3140.0 + RPM_OFFSET;
    public static final double REFERENCE_AIM = 0.82;

    private double distanceIn = Double.NaN;
    private double approachDeg = Double.NaN;
    private double baseRpm = NOMINAL_RPM;
    private double aimPosition = REFERENCE_AIM;
    private double rpmTrim;
    private boolean liveGeometry;
    private boolean hasSolution;
    private boolean outputLimited;
    private String holdReason = "waiting for valid Pinpoint geometry";

    /** Lengths in inches, heading in radians; callers mirror FAR geometry if desired. */
    public void updatePose(double robotX, double robotY, double headingRad,
                           double targetX, double targetY, boolean redAudienceCell) {
        liveGeometry = false;
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY) || !Double.isFinite(headingRad)
                || !Double.isFinite(targetX) || !Double.isFinite(targetY)) {
            holdReason = "no valid Pinpoint geometry";
            return;
        }
        if (!redAudienceCell) {
            holdReason = "selected cell has no shot calibration";
            return;
        }
        double pivotX = ServoTurretAim.pivotX(robotX, headingRad);
        double pivotY = ServoTurretAim.pivotY(robotY, headingRad);
        double lateral = pivotX - targetX;
        double forward = targetY - pivotY;
        double range = Math.hypot(lateral, forward);
        if (!Double.isFinite(range) || range < 1e-6 || forward <= 0.0) {
            holdReason = "invalid range or wrong side of cell";
            return;
        }
        updateDistance(range);
        approachDeg = Math.toDegrees(Math.atan2(lateral, forward));
    }

    /** Actual horizontal distance to the closest net; independent of turret target selection. */
    public void updateDistance(double range) {
        liveGeometry = false;
        if (!Double.isFinite(range) || range < 1e-6) {
            holdReason = "no valid closest-net distance";
            return;
        }
        double rawAim = aimForDistance(range);
        distanceIn = range;
        approachDeg = Double.NaN;
        aimPosition = clamp(rawAim, MIN_AIM, MAX_AIM);
        double rawRpm = rpmForDistance(range);
        baseRpm = clamp(rawRpm, 0.0, MAX_RPM);
        outputLimited = range > SPEED_CAP_DISTANCE_IN || aimPosition != rawAim || baseRpm != rawRpm;
        liveGeometry = true;
        hasSolution = true;
    }

    /** Fitted RPM at actual distance before output limits and driver trim. Invalid range returns NaN. */
    public static double rpmForDistance(double distanceIn) {
        if (!Double.isFinite(distanceIn) || distanceIn < 0.0) return Double.NaN;
        double u = Math.min(distanceIn, SPEED_CAP_DISTANCE_IN) - MIN_DISTANCE_IN;
        return RPM_INTERCEPT + RPM_QUADRATIC * u * u + RPM_OFFSET;
    }

    /** Linear prediction at actual distance; hardware bounds the final command to 0-1. */
    public static double aimForDistance(double distanceIn) {
        if (!Double.isFinite(distanceIn) || distanceIn < 0.0) return Double.NaN;
        return AIM_INTERCEPT + AIM_SLOPE * distanceIn;
    }

    public void adjustRpmTrim(double change) {
        if (Double.isFinite(change)) rpmTrim = clamp(rpmTrim + change, -MAX_RPM, MAX_RPM);
    }
    public double rpm() { return clamp(baseRpm + rpmTrim, 0.0, Math.min(MAX_RPM, rpmForDistance(SPEED_CAP_DISTANCE_IN))); }
    public double baseRpm() { return baseRpm; }
    public double rpmTrim() { return rpmTrim; }
    public double aimPosition() { return aimPosition; }
    public double distanceIn() { return distanceIn; }
    public double approachDeg() { return approachDeg; }
    public boolean hasLiveGeometry() { return liveGeometry; }
    public boolean isExtrapolated() { return hasSolution && isOutsideRange(distanceIn); }
    public boolean isLimited() { return outputLimited || baseRpm + rpmTrim != rpm(); }
    public String status() {
        if (!liveGeometry) return (hasSolution ? "HOLDING LAST SETTINGS: " : "INITIAL PRESET: ") + holdReason;
        if (distanceIn > SPEED_CAP_DISTANCE_IN) return "PHOTO FIT: RPM capped at 80-inch speed; -50 RPM offset";
        return isExtrapolated() ? "PHOTO FIT: extrapolating outside measured 34.67-51.00 in"
                : "PHOTO FIT: 5 pairs; R^2 RPM 0.940 / hood 0.957";
    }
    private static boolean isOutsideRange(double distance) {
        return distance < MIN_DISTANCE_IN || distance > MAX_DISTANCE_IN;
    }
    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
