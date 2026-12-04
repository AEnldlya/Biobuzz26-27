package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.FieldLocalizer;

/**
 * Pedro Pathing 3.0 robot config.
 *
 * Drivetrain values are carried over from 2.0.4; Pinpoint offsets use measured pod positions.
 * Foresight gains are tunable live via FTC Dashboard (192.168.43.1:8080/dash on the robot WiFi).
 * After changing values on the dashboard, call Constants.applyTuning() in your opmode's loop()
 * to push the new values in. For a full auto-tune, use Pedro's AutoTune at 192.168.43.1:10158.
 */
@Config
public class Constants {

    // ---- Translational correction (how hard the robot pushes back onto the path line) ----
    // kP_near: P gain when the robot is LESS than translationalErrorThreshold inches off the path.
    // kP_far:  P gain when the robot is MORE than translationalErrorThreshold inches off.
    // Near uses a higher gain for a crisp snap-to-line; far uses lower to avoid overcorrecting.
    // If the robot is jerky/oscillating on straight runs: lower kP_near first.
    public static double kP_near = 0.2;
    public static double kP_far  = 0.5;
    public static double translationalErrorThreshold = 4.0; // inches

    // ---- Heading correction (how hard the robot turns to fix its facing) ----
    // If the robot spins back and forth: lower kP_heading.
    public static double kP_heading = .7;

    // ---- Drive feedforward (how much power the robot applies per inch/sec of target speed) ----
    // Set maxForwardVelocity and maxStrafeVelocity to the robot's actual top speed (inches/sec).
    // Run the robot at full power and measure how fast it goes. kV is derived automatically.
    // If the robot is sluggish / undershoots speed targets: increase these values.
    // If the robot runs too hot and overshoots: decrease them.
    public static double maxForwardVelocity = 54.968; // in/s
    public static double maxStrafeVelocity  = 44.004; // in/s

    // ---- Braking / deceleration ----
    // naturalForwardDecel / naturalStrafeDecel: how fast the robot slows down on its own (in/s^2).
    // Pedro uses these to predict where to start braking so the robot stops at the right point.
    // If the robot overshoots waypoints: increase these. If it brakes too early: decrease them.
    public static double naturalForwardDecel = 68.3;  // in/s^2
    public static double naturalStrafeDecel  = 79.305; // in/s^2

    // ---- Path end tolerance ----
    // translationalConstraint: how close (inches) the robot must be to the target for Pedro to
    // declare the path done. Default Pedro value is 0.1 in (unrealistically tight — robot oscillates
    // near the target and never triggers done). 1.5 in works well for most robots.
    // If the robot stops too far from the target: lower this. If it never stops: raise it.
    public static double translationalConstraint = 1.5; // inches
    public static double headingConstraintDeg    = 3.0; // degrees
    public static double velocityConstraint      = 1.0; // in/s — robot must be nearly stopped

    // ---- Strafe odometry correction ----
    // Real strafe distance / strafe distance the Pinpoint reports. Forward was accurate, but a
    // 109 in strafe read as 20 in, so the strafe pod is under-counting ticks. To retune: push the
    // robot straight left a measured distance and set this to (measured / reported) * current value.
    // Read at INIT, so restart the opmode after changing it on the dashboard.
    public static double strafeTickMultiplier = 109.0 / 20.0;

    // -----------------------------------------------------------------------

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftMotor");
        c.frontRightName.set("frontRightMotor");
        c.backLeftName.set("backLeftMotor");
        c.backRightName.set("backRightMotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.5);
        c.yPodOffset.set(-5.5);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.resetMode.set(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    });

    // Preset Foresight values are commented out while tuning with the Pedro tuner
    // (192.168.43.1:10158). Paste the tuner's generated config here when it finishes.
    // Until then Foresight uses Pedro's built-in defaults.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {});

    /*
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.piecewise(Controller.proportional(kP_near)).put(translationalErrorThreshold, Controller.proportional(kP_far)));
        c.strafeTranslational.set(Controller.piecewise(Controller.proportional(kP_near)).put(translationalErrorThreshold, Controller.proportional(kP_far)));
        c.coast.set(Controller.proportionalFeedforward(1.0 / maxForwardVelocity));
        c.brake.set(Controller.proportionalFeedforward(1.0 / maxForwardVelocity));
        c.headingFeedback.set(Controller.proportional(kP_heading));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.02, 0.04));
        c.linearBrakeCoefficients.set(Matrix.diag(0.02, 0.02));
        c.quadraticBrakeCoefficients.set(Matrix.diag(1.0 / (2 * naturalForwardDecel), 1.0 / (2 * naturalStrafeDecel)));
        c.maxAchievableForwardVelocity.set(maxForwardVelocity);
        c.maxAchievableStrafeVelocity.set(maxStrafeVelocity);
        c.naturalForwardDeceleration.set(naturalForwardDecel);
        c.naturalStrafeDeceleration.set(naturalStrafeDecel);
        c.translationalConstraint.set(translationalConstraint);
        c.headingConstraint.set(Math.toRadians(headingConstraintDeg));
        c.velocityConstraint.set(velocityConstraint);
    });
*/
    /**
     * Call this in your opmode's loop() while tuning to push dashboard changes into Pedro live.
     * Not needed during competition — the values are baked in at INIT.
     */
    public static void applyTuning() {
        // Commented out with the preset Foresight values above, so this does nothing while tuning.
        /*
        foresightConfig.forwardTranslational.set(Controller.piecewise(Controller.proportional(kP_near)).put(translationalErrorThreshold, Controller.proportional(kP_far)));
        foresightConfig.strafeTranslational.set(Controller.piecewise(Controller.proportional(kP_near)).put(translationalErrorThreshold, Controller.proportional(kP_far)));
        foresightConfig.coast.set(Controller.proportionalFeedforward(1.0 / maxForwardVelocity));
        foresightConfig.brake.set(Controller.proportionalFeedforward(1.0 / maxForwardVelocity));
        foresightConfig.headingFeedback.set(Controller.proportional(kP_heading));
        foresightConfig.quadraticBrakeCoefficients.set(Matrix.diag(1.0 / (2 * naturalForwardDecel), 1.0 / (2 * naturalStrafeDecel)));
        foresightConfig.maxAchievableForwardVelocity.set(maxForwardVelocity);
        foresightConfig.maxAchievableStrafeVelocity.set(maxStrafeVelocity);
        foresightConfig.naturalForwardDeceleration.set(naturalForwardDecel);
        foresightConfig.naturalStrafeDeceleration.set(naturalStrafeDecel);
        foresightConfig.translationalConstraint.set(translationalConstraint);
        foresightConfig.headingConstraint.set(Math.toRadians(headingConstraintDeg));
        foresightConfig.velocityConstraint.set(velocityConstraint);
        */
    }

    public static FieldLocalizer localizer(HardwareMap hardwareMap) {
        return new FieldLocalizer(hardwareMap, localizerConfig, strafeTickMultiplier);
    }

    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Algorithm algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), algorithm());
    }
}
