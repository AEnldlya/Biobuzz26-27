package org.firstinspires.ftc.teamcode;

/**
 * Experimental six-shot, turret-pivot calibration for the RED AUDIENCE cell.
 * Replaces the old two-point distance fit and its -50 RPM offset completely.
 * Calibration headings were approximately 180 degrees: pivot = (robotX + 1.5, robotY).
 * Target: Field's (59.25, 57) inches. Ridge penalty 1 on standardized u, q, u*q features.
 * RPM = B + C*u + A*q + I*u*q; u = hood command - 0.08;
 * q = (pivotX - targetX) / horizontal pivot distance, a signed FIELD approach sine.
 * Distance is a range check; this sparse fit has no independent distance term.
 * Prefer 3120 RPM, solve hood, bound it to measured 0.02-0.11, then recompute RPM.
 * Driver trim is a direct RPM correction and does not change the hood.
 */
public final class TeleOpShotRegression {
    public static final double NOMINAL_RPM = 3120.0;
    public static final double REFERENCE_AIM = 0.08;
    public static final double MIN_AIM = 0.02;
    public static final double MAX_AIM = 0.11;
    public static final double MIN_DISTANCE_IN = 38.64;
    public static final double MAX_DISTANCE_IN = 52.94;
    // Rounded outward from measured pivot angles (-22.745 to 35.277 degrees).
    public static final double MIN_APPROACH_DEG = -23.0;
    public static final double MAX_APPROACH_DEG = 36.0;
    // Fitted value 3107.1275848622354, lowered 50 RPM on 2026-11-29 (driver request: "a little
    // lower"), then raised +100 on 2026-12-01 (auto far shot undershooting).
    private static final double INTERCEPT = 3107.1275848622354 + 50.0;
    private static final double SERVO_COEFFICIENT = 788.5826552207988;
    private static final double APPROACH_COEFFICIENT = 84.9679690067392;
    private static final double INTERACTION_COEFFICIENT = 1746.4997461763824;
    private static final double MAX_RPM = 6000.0;
    /** Turret pivot (inches forward of robot center) the fit was calibrated with. */
    static final double CALIBRATION_PIVOT_FORWARD_IN = -1.5;

    private double distanceIn = Double.NaN;
    private double approachDeg = Double.NaN;
    private double baseRpm = NOMINAL_RPM;
    private double aimPosition = REFERENCE_AIM;
    private double rpmTrim;
    private boolean liveGeometry;
    private boolean hasSolution;
    private boolean outputLimited;
    private String holdReason = "waiting for valid Pinpoint geometry";

    /** Same target as ServoTurret; calibration pivot offset. Lengths in inches, heading in radians. */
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
        // The fit was calibrated with the pivot 1.5 in behind center. Keep that here so the fit
        // sees the same inputs it was calibrated on (the turret aim uses the re-measured 1.0 in).
        double pivotX = robotX + CALIBRATION_PIVOT_FORWARD_IN * Math.cos(headingRad);
        double pivotY = robotY + CALIBRATION_PIVOT_FORWARD_IN * Math.sin(headingRad);
        double lateral = pivotX - targetX;
        double forward = targetY - pivotY;
        double range = Math.hypot(lateral, forward);
        if (!Double.isFinite(range) || range < 1e-6 || forward <= 0.0) {
            holdReason = "invalid range or wrong side of cell";
            return;
        }
        double angle = Math.toDegrees(Math.atan2(lateral, forward));
        if (angle < MIN_APPROACH_DEG || angle > MAX_APPROACH_DEG) {
            holdReason = "approach outside calibrated -23 to +36 degrees";
            return;
        }
        double q = lateral / range;
        double rawAim = servoForRpm(NOMINAL_RPM, q);
        if (!Double.isFinite(rawAim)) {
            holdReason = "no finite hood solution";
            return;
        }
        double boundedAim = clamp(rawAim, MIN_AIM, MAX_AIM);
        double rawRpm = rpmForServo(boundedAim, q);
        if (!Double.isFinite(rawRpm)) {
            holdReason = "no finite RPM solution";
            return;
        }
        distanceIn = range;
        approachDeg = angle;
        aimPosition = boundedAim;
        baseRpm = clamp(rawRpm, 0.0, MAX_RPM);
        outputLimited = boundedAim != rawAim || baseRpm != rawRpm;
        liveGeometry = true;
        hasSolution = true;
    }

    /** Servo is a normalized command, not degrees. Invalid arguments return NaN. */
    public static double rpmForServo(double servoPosition, double signedApproachSine) {
        if (!Double.isFinite(servoPosition) || servoPosition < 0.0 || servoPosition > 1.0
                || !validSine(signedApproachSine)) return Double.NaN;
        double u = servoPosition - REFERENCE_AIM;
        return INTERCEPT + SERVO_COEFFICIENT * u + APPROACH_COEFFICIENT * signedApproachSine
                + INTERACTION_COEFFICIENT * u * signedApproachSine;
    }

    /** Unbounded inverse; bound hood then recompute the paired RPM before commanding hardware. */
    public static double servoForRpm(double rpm, double signedApproachSine) {
        if (!Double.isFinite(rpm) || !validSine(signedApproachSine)) return Double.NaN;
        double slope = SERVO_COEFFICIENT + INTERACTION_COEFFICIENT * signedApproachSine;
        if (slope <= 1e-6) return Double.NaN;
        return REFERENCE_AIM + (rpm - INTERCEPT - APPROACH_COEFFICIENT * signedApproachSine) / slope;
    }

    public void adjustRpmTrim(double change) {
        if (Double.isFinite(change)) rpmTrim = clamp(rpmTrim + change, -MAX_RPM, MAX_RPM);
    }
    public double rpm() { return clamp(baseRpm + rpmTrim, 0.0, MAX_RPM); }
    public double baseRpm() { return baseRpm; }
    public double rpmTrim() { return rpmTrim; }
    public double aimPosition() { return aimPosition; }
    public double distanceIn() { return distanceIn; }
    public double approachDeg() { return approachDeg; }
    public boolean hasLiveGeometry() { return liveGeometry; }
    public boolean isExtrapolated() {
        return hasSolution && (distanceIn < MIN_DISTANCE_IN || distanceIn > MAX_DISTANCE_IN);
    }
    public boolean isLimited() { return outputLimited || baseRpm + rpmTrim != rpm(); }
    public String status() {
        if (!liveGeometry) return (hasSolution ? "HOLDING LAST SETTINGS: " : "INITIAL PRESET: ") + holdReason;
        return isExtrapolated() ? "PIVOT FIT: distance outside measured 38.64-52.94 in"
                : "PIVOT FIT: experimental six-shot calibration";
    }
    private static boolean validSine(double value) {
        return Double.isFinite(value) && value >= -1.0 && value <= 1.0;
    }
    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
