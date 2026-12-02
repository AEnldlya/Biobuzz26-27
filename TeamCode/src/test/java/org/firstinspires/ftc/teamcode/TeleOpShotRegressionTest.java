package org.firstinspires.ftc.teamcode;

/** Numerical fit, real pivot geometry, bounded pair selection, trim and dropout checks. */
public final class TeleOpShotRegressionTest {
    private static int checks;
    private static final double GX = 59.25, GY = 57.0;
    public static void main(String[] args) {
        double[][] samples = {
                {41.4,18,.08,3074.2764729244727}, {52.15,15.31,.11,3112.4980552567736},
                {64.77,18.87,.07,3111.4641134611984}, {75.31,12.81,.09,3152.840546044128},
                {88.34,13.76,.11,3210.1170253007467}, {85.84,14.94,.02,3048.8037870126827}};
        for (double[] row : samples) {
            double lateral = row[0] + 1.5 - GX;
            double q = lateral / Math.hypot(lateral, GY - row[1]);
            near(TeleOpShotRegression.rpmForServo(row[2], q), row[3], "independent Python ridge prediction");
            near(TeleOpShotRegression.servoForRpm(row[3], q), row[2], "inverse recovers original servo");
        }
        TeleOpShotRegression fit = new TeleOpShotRegression();
        near(fit.rpm(),3120,"initial nominal RPM");
        near(fit.aimPosition(),.08,"initial hood preset");
        check(!fit.hasLiveGeometry() && fit.status().contains("PRESET"),"initial preset marked");
        fit.updatePose(57,7,Math.PI,GX,GY,true);
        near(fit.distanceIn(),50.00562468362934,"same starting pivot distance as turret tracking");
        near(fit.approachDeg(),-0.8593722436446809,"field approach sign at start");
        check(fit.hasLiveGeometry() && !fit.isExtrapolated(),"start has live calibrated geometry");

        // Same physical pivot and target despite different chassis headings.
        for (double heading : new double[]{0,Math.PI/2,Math.PI,-Math.PI/2}) {
            fit.updatePose(GX+1.5*Math.cos(heading),12+1.5*Math.sin(heading),heading,GX,GY,true);
            near(fit.distanceIn(),45,"pivot offset rotated with chassis");
            near(fit.approachDeg(),0,"heading is not added to field approach angle");
            near(fit.aimPosition(),.09632348245620545,"straight-on hood solution");
            near(fit.rpm(),3120,"straight-on nominal RPM");
        }
        fit.updatePose(75.31,12.81,Math.PI,GX,GY,true);
        near(fit.aimPosition(),.06709132341489084,"pivot-corrected fourth-position hood");
        near(fit.rpm(),3120,"fourth-position nominal RPM");
        check(!fit.isLimited(),"in-range inverse needs no clipping");
        fit.updatePose(41.4,18,Math.PI,GX,GY,true);
        near(fit.aimPosition(),.11,"servo capped at measured upper limit");
        near(fit.rpm(),3077.6765099241948,"RPM recomputed after clipping servo");
        check(fit.isLimited(),"bounded pair reported");
        double heldHood=fit.aimPosition(), heldRpm=fit.rpm();
        fit.adjustRpmTrim(60);
        near(fit.rpm(),heldRpm+60,"direct driver RPM trim");
        near(fit.aimPosition(),heldHood,"RPM trim leaves hood alone");
        fit.updatePose(75.31,12.81,Math.PI,GX,GY,true);
        near(fit.rpm(),3180,"trim persists after geometry update");
        heldHood=fit.aimPosition();heldRpm=fit.rpm();
        double[][] bad = {
                {Double.NaN,12,Math.PI,GX,GY}, {57,Double.POSITIVE_INFINITY,Math.PI,GX,GY},
                {57,12,Double.NaN,GX,GY}, {57,12,Math.PI,Double.NaN,GY},
                {57,12,Math.PI,GX,Double.NEGATIVE_INFINITY},
                {GX-1.5,GY,Math.PI,GX,GY}, {GX-1.5,90,Math.PI,GX,GY},
                {20,12,Math.PI,GX,GY}, {120,12,Math.PI,GX,GY},
                {Double.MAX_VALUE,12,Math.PI,-Double.MAX_VALUE,GY}};
        for (double[] pose : bad) {
            fit.updatePose(pose[0],pose[1],pose[2],pose[3],pose[4],true);
            check(!fit.hasLiveGeometry() && fit.status().contains("HOLDING"),"unusable geometry marked held");
            near(fit.rpm(),heldRpm,"unusable geometry holds RPM");
            near(fit.aimPosition(),heldHood,"unusable geometry holds hood");
        }
        fit.updatePose(57,130,Math.PI,GX,87,false);
        check(!fit.hasLiveGeometry() && fit.status().contains("no shot calibration"),"far cell not assumed calibrated");
        near(fit.rpm(),heldRpm,"far cell holds settings");
        fit.updatePose(GX-1.5,-43,Math.PI,GX,GY,true);
        check(fit.hasLiveGeometry() && fit.isExtrapolated(),"unmeasured distance explicitly labeled");
        fit.updatePose(GX-1.5,12,Math.PI,GX,GY,true);
        check(fit.hasLiveGeometry() && !fit.isExtrapolated(),"fresh geometry recovers");
        fit.adjustRpmTrim(Double.NaN);near(fit.rpm(),3180,"invalid trim ignored");
        fit.adjustRpmTrim(Double.MAX_VALUE);near(fit.rpm(),6000,"RPM upper limit");
        fit.adjustRpmTrim(-Double.MAX_VALUE);near(fit.rpm(),0,"RPM cannot reverse");
        check(Double.isNaN(TeleOpShotRegression.servoForRpm(3120,-1)),"invalid inverse slope rejected");
        check(Double.isNaN(TeleOpShotRegression.rpmForServo(.08,2)),"invalid sine rejected");
        check(Double.isNaN(TeleOpShotRegression.rpmForServo(Double.NaN,0)),"invalid servo rejected");
        System.out.println("TeleOpShotRegression: "+checks+" checks passed");
    }
    private static void near(double actual,double expected,String message) {
        check(Double.isFinite(actual) && Math.abs(actual-expected)<1e-8,message+" (actual "+actual+", expected "+expected+")");
    }
    private static void check(boolean result,String message) {
        checks++;
        if (!result) throw new AssertionError(message);
    }
}
