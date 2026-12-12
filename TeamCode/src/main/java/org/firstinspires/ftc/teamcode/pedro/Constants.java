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

    // Values marked "tuned" come from the ForesightTuner auto-tune run on 2026-12-08.

    // ---- Translational correction (how hard the robot pushes back onto the path line) ----
    // _near: P gain when the robot is LESS than translationalErrorThreshold inches off the path.
    // _far:  P gain when the robot is MORE than that. Far is the stronger gain so big errors close
    // fast; near is softer so the robot settles onto the line without oscillating.
    // If the robot is jerky/oscillating on straight runs: lower the _near gain first.
    public static double kP_forward_near = 0.25871; // tuned
    public static double kP_forward_far  = 0.70021; // tuned
    public static double kP_strafe_near  = 0.14833; // tuned
    public static double kP_strafe_far   = 0.40147; // tuned
    public static double translationalErrorThreshold = 2.5; // inches (the tuner's gains assume 2.5)

    // ---- Heading correction (how hard the robot turns to fix its facing) ----
    // NOT tuned: the tuner's heading test returned NaN, so this stays hand-set.
    // If the robot spins back and forth: lower kP_heading.
    public static double kP_heading = .7;

    // ---- Drive feedforward ----
    // maxForwardVelocity / maxStrafeVelocity: top speed at full power (in/s). RedAuto also caps
    // its path speed as a fraction of maxForwardVelocity.
    public static double maxForwardVelocity = 60.195; // in/s, tuned
    public static double maxStrafeVelocity  = 41.879; // in/s, tuned
    // coastKV / brakeKV: power per in/s of target speed while cruising / while slowing down.
    // If the robot is sluggish / undershoots speed targets: raise them. If it runs hot: lower them.
    public static double coastKV = 0.020362; // tuned
    public static double brakeKV = 0.017307; // tuned

    // ---- Braking / deceleration ----
    // naturalForwardDecel / naturalStrafeDecel: how fast the robot slows down on its own (in/s^2).
    // Pedro uses these to predict where to start braking so the robot stops at the right point.
    // If the robot overshoots waypoints: increase these. If it brakes too early: decrease them.
    public static double naturalForwardDecel = 34.052; // in/s^2, tuned
    public static double naturalStrafeDecel  = 80.384; // in/s^2, tuned (old value was 79.3)

    // Predicted stopping distance when Pedro brakes: d = linear * v + quadratic * v^2
    // (d in inches, v in in/s).
    public static double forwardBrakeLinear    = 0.081092;  // tuned
    public static double forwardBrakeQuadratic = 0.0030998; // tuned
    // NOT tuned: the strafe braking fit came back as 0.688 v - 0.0129 v^2. A negative v^2 term
    // predicts SHORTER stops at higher speed and has no answer beyond ~9 in, which breaks Pedro's
    // brake-point math for any move more than ~26 deg off straight ahead. Kept the old estimate:
    // a small linear term plus v^2 / (2 * naturalStrafeDecel).
    public static double strafeBrakeLinear = 0.02;

    // ---- Path end tolerance ----
    // translationalConstraint: how close (inches) the robot must be to the target for Pedro to
    // declare the path done. Default Pedro value is 0.1 in (unrealistically tight — robot oscillates
    // near the target and never triggers done). 1.5 in works well for most robots.
    // If the robot stops too far from the target: lower this. If it never stops: raise it.
    public static double translationalConstraint = 1.5; // inches
    public static double headingConstraintDeg    = 3.0; // degrees
    public static double velocityConstraint      = 1.0; // in/s — robot must be nearly stopped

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
        // Measured 2026-12-06 from the center of the 18 x 14 in footprint (same point the
        // resets, start pose and turret pivot use).
        c.xPodOffset.set(1.25);  // forward pod: 1.25 in LEFT of center (left = +)
        c.yPodOffset.set(-6.0);  // strafe pod: 6 in BEHIND center (forward = +)
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.resetMode.set(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // Shared Y/strafe encoder direction for drivetrain, turret localization and PedroPathing.
        // Keep REVERSED (confirmed 2026-12-07); do not add another Y sign flip downstream.
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.piecewise(Controller.proportional(kP_forward_near)).put(translationalErrorThreshold, Controller.proportional(kP_forward_far)));
        c.strafeTranslational.set(Controller.piecewise(Controller.proportional(kP_strafe_near)).put(translationalErrorThreshold, Controller.proportional(kP_strafe_far)));
        c.coast.set(Controller.proportionalFeedforward(coastKV));
        c.brake.set(Controller.proportionalFeedforward(brakeKV));
        c.headingFeedback.set(Controller.proportional(kP_heading));
        // NOT tuned: the tuner gave (3.71, -0.438), i.e. ~7 rad (400 deg) of predicted turn while
        // braking from 3 rad/s, and a negative v^2 term. Kept the previous preset.
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.02, 0.04));
        c.linearBrakeCoefficients.set(Matrix.diag(forwardBrakeLinear, strafeBrakeLinear));
        c.quadraticBrakeCoefficients.set(Matrix.diag(forwardBrakeQuadratic, 1.0 / (2 * naturalStrafeDecel)));
        c.maxAchievableForwardVelocity.set(maxForwardVelocity);
        c.maxAchievableStrafeVelocity.set(maxStrafeVelocity);
        c.naturalForwardDeceleration.set(naturalForwardDecel);
        c.naturalStrafeDeceleration.set(naturalStrafeDecel);
        c.translationalConstraint.set(translationalConstraint);
        c.headingConstraint.set(Math.toRadians(headingConstraintDeg));
        c.velocityConstraint.set(velocityConstraint);
    });

    /**
     * Call this in your opmode's loop() while tuning to push dashboard changes into Pedro live.
     * Not needed during competition — the values are baked in at INIT.
     */
    public static void applyTuning() {
        foresightConfig.forwardTranslational.set(Controller.piecewise(Controller.proportional(kP_forward_near)).put(translationalErrorThreshold, Controller.proportional(kP_forward_far)));
        foresightConfig.strafeTranslational.set(Controller.piecewise(Controller.proportional(kP_strafe_near)).put(translationalErrorThreshold, Controller.proportional(kP_strafe_far)));
        foresightConfig.coast.set(Controller.proportionalFeedforward(coastKV));
        foresightConfig.brake.set(Controller.proportionalFeedforward(brakeKV));
        foresightConfig.headingFeedback.set(Controller.proportional(kP_heading));
        foresightConfig.linearBrakeCoefficients.set(Matrix.diag(forwardBrakeLinear, strafeBrakeLinear));
        foresightConfig.quadraticBrakeCoefficients.set(Matrix.diag(forwardBrakeQuadratic, 1.0 / (2 * naturalStrafeDecel)));
        foresightConfig.maxAchievableForwardVelocity.set(maxForwardVelocity);
        foresightConfig.maxAchievableStrafeVelocity.set(maxStrafeVelocity);
        foresightConfig.naturalForwardDeceleration.set(naturalForwardDecel);
        foresightConfig.naturalStrafeDeceleration.set(naturalStrafeDecel);
        foresightConfig.translationalConstraint.set(translationalConstraint);
        foresightConfig.headingConstraint.set(Math.toRadians(headingConstraintDeg));
        foresightConfig.velocityConstraint.set(velocityConstraint);
    }

    public static FieldLocalizer localizer(HardwareMap hardwareMap) {
        return new FieldLocalizer(hardwareMap, localizerConfig);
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
