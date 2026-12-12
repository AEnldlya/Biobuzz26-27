package org.firstinspires.ftc.teamcode;

/** Photo fit quality, independent refit, geometry, limits, trim and dropout checks. */
public final class TeleOpShotRegressionTest {
    private static int checks;
    // Speed/location photos: 1/2, 4/3, 5/6, 8/7, 9/10.
    private static final double[] DISTANCE = {50.07, 51.0, 47.16, 34.67, 45.05};
    private static final double[] RPM = {3140, 3140, 3090, 3030, 3050};
    private static final double[] HOOD = {.82, .84, .87, .96, .88};
    public static void main(String[] args) {
        double[] quadraticInput = new double[DISTANCE.length];
        for (int i = 0; i < DISTANCE.length; i++) quadraticInput[i] = Math.pow(DISTANCE[i] - 34.67, 2);
        double[] rpmFit = refit(quadraticInput, RPM, -1);
        double[] hoodFit = refit(DISTANCE, HOOD, -1);
        double[] predictedRpm = new double[DISTANCE.length], predictedHood = new double[DISTANCE.length];
        for (int i = 0; i < DISTANCE.length; i++) {
            predictedRpm[i] = TeleOpShotRegression.rpmForDistance(DISTANCE[i]) - TeleOpShotRegression.RPM_OFFSET;
            predictedHood[i] = TeleOpShotRegression.aimForDistance(DISTANCE[i]);
            near(predictedRpm[i], rpmFit[0] + rpmFit[1] * quadraticInput[i], "independent RPM refit");
            near(predictedHood[i], hoodFit[0] + hoodFit[1] * DISTANCE[i], "independent hood refit");
        }
        near(rSquared(RPM, predictedRpm), TeleOpShotRegression.RPM_R_SQUARED, "RPM R squared");
        near(rSquared(HOOD, predictedHood), TeleOpShotRegression.AIM_R_SQUARED, "hood R squared");
        check(rSquared(RPM, predictedRpm) > .8 && rSquared(HOOD, predictedHood) > .8, "requested threshold");
        predictedHood[3] = Math.min(1.0, predictedHood[3]);
        check(rSquared(HOOD, predictedHood) > .8, "bounded hardware hood also exceeds threshold");
        near(leaveOneOut(quadraticInput, RPM), .7684425996411495, "RPM leave-one-out");
        near(leaveOneOut(DISTANCE, HOOD), .8885991129902504, "hood leave-one-out");

        TeleOpShotRegression fit = new TeleOpShotRegression();
        near(fit.rpm(), 3090, "initial RPM lowered 50");
        near(fit.aimPosition(), .82, "initial hood");
        check(!fit.hasLiveGeometry() && fit.status().contains("PRESET"), "preset labeled");
        double gx = 59.25, gy = 57;
        // The closest-net input must switch even if turret hysteresis retains AUDIENCE.
        com.pedropathing.math.Pose nearMidline = new com.pedropathing.math.Pose(gx - 1, 73, Math.PI);
        check(RedGoalDistance.closestRedCell(nearMidline, Field.CellSide.AUDIENCE)
                == Field.CellSide.AUDIENCE, "turret target can retain audience near midline");
        near(RedGoalDistance.closestNetDistance(nearMidline), 14, "regression uses closer far net despite hysteresis");
        fit.updateDistance(RedGoalDistance.closestNetDistance(nearMidline));
        near(fit.distanceIn(), 14, "closest-net distance reaches regression");
        near(fit.rpm(), TeleOpShotRegression.rpmForDistance(14), "closest-net RPM");
        com.pedropathing.math.Pose audiencePose = new com.pedropathing.math.Pose(gx - 1, 7, Math.PI);
        com.pedropathing.math.Pose farPose = new com.pedropathing.math.Pose(gx - 1, 137, Math.PI);
        near(RedGoalDistance.closestNetDistance(audiencePose), 50, "audience net is closest");
        near(RedGoalDistance.closestNetDistance(farPose), 50, "far net is closest");
        near(RedGoalDistance.closestNetDistance(new com.pedropathing.math.Pose(gx - 1, 72, Math.PI)),
                15, "equal distance at midline");
        double closestRpm = fit.rpm(), closestHood = fit.aimPosition();
        fit.updateDistance(RedGoalDistance.closestNetDistance(null));
        check(!fit.hasLiveGeometry(), "missing pose invalidates closest range");
        near(fit.rpm(), closestRpm, "missing range holds RPM");
        near(fit.aimPosition(), closestHood, "missing range holds hood");
        for (double heading : new double[]{0, Math.PI / 2, Math.PI, -Math.PI / 2}) {
            double px = ServoTurretAim.PIVOT_FORWARD_IN * Math.cos(heading);
            double py = ServoTurretAim.PIVOT_FORWARD_IN * Math.sin(heading);
            fit.updatePose(gx - px, gy - 45 - py, heading, gx, gy, true);
            near(fit.distanceIn(), 45, "rotated shared pivot");
            near(fit.rpm(), TeleOpShotRegression.rpmForDistance(45), "pose RPM");
            near(fit.aimPosition(), TeleOpShotRegression.aimForDistance(45), "pose hood");
        }
        double previousRpm = -1, previousHood = 2;
        for (double d = 1; d <= 150; d += .1) {
            fit.updatePose(gx - 1, gy - d, Math.PI, gx, gy, true);
            if (d >= 34.8) check(fit.rpm() >= previousRpm - 1e-8, "monotone RPM above quadratic vertex");
            check(fit.aimPosition() <= previousHood + 1e-8, "monotone hood");
            check(fit.aimPosition() >= 0 && fit.aimPosition() <= 1, "hardware hood limits");
            near(fit.baseRpm(), Math.min(6000, TeleOpShotRegression.rpmForDistance(d)), "actual distance RPM");
            previousRpm = fit.rpm(); previousHood = fit.aimPosition();
        }
        check(fit.isExtrapolated() && fit.isLimited() && fit.status().contains("80-inch"), "speed cap labeled");
        near(fit.baseRpm(), TeleOpShotRegression.rpmForDistance(80), "80-inch speed cap");
        for (double d : new double[]{80, 80.01, 100, 150}) {
            fit.updateDistance(d);
            near(fit.rpm(), TeleOpShotRegression.rpmForDistance(80), "far shots capped at 80-inch speed");
        }
        double cap = fit.rpm();
        fit.adjustRpmTrim(500);
        near(fit.rpm(), cap, "positive trim cannot bypass speed cap");
        fit.adjustRpmTrim(-500);
        for (double d : new double[]{20, 60}) {
            fit.updatePose(gx - 1, gy - d, Math.PI, gx, gy, true);
            near(fit.baseRpm(), 3019.497147290056 + .4592580508257842 * Math.pow(d - 34.67, 2) - 50, "quadratic lowered 50 beyond samples");
            near(fit.aimPosition(), Math.min(1, 1.239722790872492 - .008021995851557185 * d), "hood continues beyond samples");
            check(fit.isExtrapolated(), "outside measurement range reported");
        }
        check(!fit.isLimited(), "extrapolation alone is not output limiting");
        fit.updatePose(gx - 1, gy - 45, Math.PI, gx, gy, true);
        double heldRpm = fit.rpm(), heldHood = fit.aimPosition();
        fit.adjustRpmTrim(60);
        near(fit.rpm(), heldRpm + 60, "driver trim");
        near(fit.aimPosition(), heldHood, "trim keeps hood");
        double[][] bad = {{Double.NaN, 12, 0, gx, gy}, {57, Double.POSITIVE_INFINITY, 0, gx, gy},
                {57, 12, Double.NaN, gx, gy}, {57, 12, 0, Double.NaN, gy},
                {gx - 1, gy, Math.PI, gx, gy}, {gx - 1, gy + 20, Math.PI, gx, gy},
                {Double.MAX_VALUE, 12, 0, -Double.MAX_VALUE, gy}};
        for (double[] p : bad) {
            fit.updatePose(p[0], p[1], p[2], p[3], p[4], true);
            check(!fit.hasLiveGeometry() && fit.status().contains("HOLDING"), "dropout labeled held");
            near(fit.rpm(), heldRpm + 60, "dropout holds RPM");
            near(fit.aimPosition(), heldHood, "dropout holds hood");
        }
        fit.updatePose(57, 130, Math.PI, gx, 87, false);
        check(!fit.hasLiveGeometry(), "uncalibrated cell rejected");
        fit.updatePose(gx - 1, gy - 45, Math.PI, gx, gy, true);
        check(fit.hasLiveGeometry() && !fit.isExtrapolated(), "geometry recovers");
        near(fit.rpm(), heldRpm + 60, "trim persists");
        fit.adjustRpmTrim(Double.NaN); near(fit.rpm(), heldRpm + 60, "invalid trim ignored");
        fit.adjustRpmTrim(Double.MAX_VALUE); near(fit.rpm(), TeleOpShotRegression.rpmForDistance(80), "RPM cap");
        fit.adjustRpmTrim(-Double.MAX_VALUE); near(fit.rpm(), 0, "nonnegative RPM");
        check(Double.isNaN(TeleOpShotRegression.rpmForDistance(Double.NaN)), "invalid range rejected");
        check(Double.isNaN(TeleOpShotRegression.aimForDistance(-1)), "negative range rejected");
        System.out.println("TeleOpShotRegression: " + checks + " checks passed; R^2 RPM "
                + TeleOpShotRegression.RPM_R_SQUARED + "; hood " + TeleOpShotRegression.AIM_R_SQUARED);
    }
    private static double[] refit(double[] x, double[] y, int skip) {
        double mx = 0, my = 0; int n = 0;
        for (int i = 0; i < x.length; i++) if (i != skip) { mx += x[i]; my += y[i]; n++; }
        mx /= n; my /= n;
        double numerator = 0, denominator = 0;
        for (int i = 0; i < x.length; i++) if (i != skip) {
            numerator += (x[i] - mx) * (y[i] - my); denominator += (x[i] - mx) * (x[i] - mx);
        }
        double slope = numerator / denominator;
        return new double[]{my - slope * mx, slope};
    }
    private static double leaveOneOut(double[] x, double[] y) {
        double[] predictions = new double[y.length];
        for (int i = 0; i < y.length; i++) {
            double[] c = refit(x, y, i); predictions[i] = c[0] + c[1] * x[i];
        }
        return rSquared(y, predictions);
    }
    private static double rSquared(double[] actual, double[] predicted) {
        double mean = 0; for (double v : actual) mean += v; mean /= actual.length;
        double residual = 0, total = 0;
        for (int i = 0; i < actual.length; i++) {
            residual += Math.pow(actual[i] - predicted[i], 2); total += Math.pow(actual[i] - mean, 2);
        }
        return 1 - residual / total;
    }
    private static void near(double actual, double expected, String message) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-8, message + ": " + actual);
    }
    private static void check(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }
}
