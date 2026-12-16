package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import java.lang.reflect.Proxy;

/** Exercise actual SDK servo outputs against a simulated controller, without robot hardware. */
public final class ServoTurretOutputTest {
    private static int checks;
    private static final Pose ROBOT = new Pose(1, 0, 0); // turret pivot at the origin
    private static final Pose GOAL = new Pose(48, 0, 0);

    public static void main(String[] args) {
        double originalTrim = ServoTurretAim.SERVO2_TRIM;
        try {
            ServoTurretAim.SERVO2_TRIM = 0;
            for (boolean auto : new boolean[]{false, true}) verifyOutputs(auto);
            verifyPorts();
            verifyMovingLead();
            System.out.println("ServoTurretOutput: " + checks + " checks passed");
        } finally {
            ServoTurretAim.SERVO2_TRIM = originalTrim;
        }
    }

    private static void verifyOutputs(boolean auto) {
        Controller controller = new Controller();
        ServoImplEx first = controller.servo(0);
        ServoImplEx second = controller.servo(1);
        first.setDirection(Servo.Direction.REVERSE);
        second.setDirection(Servo.Direction.REVERSE);
        first.scaleRange(.2, .8);
        second.scaleRange(.1, .7);
        ServoTurret turret = new ServoTurret(first, second, false);
        check(controller.totalWrites == 0, "reset lockout sends no hardware commands");
        turret.update((Pose) null, null, false);
        turret.updateAuto(null, null, null, .5);
        check(controller.totalWrites == 0, "invalid pose leaves both outputs untouched");
        turret.stop();
        check(controller.totalWrites == 0, "stopping before reset does not initialize the outputs");
        turret.update(ROBOT, GOAL, true); // deliberately resume after stop

        check(controller.positionsWritten[0] == 1 && controller.positionsWritten[1] == 1,
                "first valid pose writes both ports, even for a neutral target");
        for (int port = 0; port < 2; port++) {
            near(controller.positions[port], .5, "SDK direction and scaling restored on each servo");
            check(controller.enabled[port], "PWM explicitly enabled on each port");
            near(controller.ranges[port].usPulseLower, 500, "PWM lower bound");
            near(controller.ranges[port].usPulseUpper, 2500, "PWM upper bound");
        }

        second.setPwmDisable();
        update(turret, auto);
        check(controller.enabled[1], "stationary update recovers a disabled second servo");
        check(controller.positionsWritten[0] == 2 && controller.positionsWritten[1] == 2,
                "holding a target still resends both positions");
        near(controller.positions[0], controller.positions[1], "same direction commands match");

        ServoTurretAim.SERVO2_TRIM = .02;
        update(turret, auto);
        near(controller.positions[0], .5, "legacy trim leaves servo 1 stationary");
        near(controller.positions[1], .5, "legacy trim cannot offset servo 2");
        ServoTurretAim mapping = new ServoTurretAim();
        near(mapping.servo1Position(), mapping.servo2Position(), "aim mapping ignores legacy trim too");
        for (double side : new double[]{-48, 48}) {
            Pose sideGoal = new Pose(0, side);
            if (auto) turret.updateAuto(ROBOT, new Velocity(0, 0, 0), sideGoal, .5);
            else turret.update(ROBOT, sideGoal, false);
            near(controller.positions[0], controller.positions[1], "non-neutral commands match on both ports");
        }

        turret.update(ROBOT, GOAL, true);
        check(!controller.enabled[0] && !controller.enabled[1], "pause removes BOTH PWM signals");
        int pausedWrites = controller.totalWrites;
        update(turret, auto);
        check(controller.totalWrites == pausedWrites, "pause issues no output writes");
        turret.update(ROBOT, GOAL, true);
        check(controller.totalWrites > pausedWrites, "resume restores paired output writes");
        check(controller.enabled[0] && controller.enabled[1], "resume enables both ports");

        first.setPwmDisable();
        second.setPwmDisable();
        turret.center();
        near(controller.positions[0], .5, "handoff centers first servo exactly");
        near(controller.positions[1], .5, "handoff centers second servo exactly despite trim");
        check(controller.enabled[0] && controller.enabled[1], "handoff enables both servo outputs");
        int centeredWrites = controller.totalWrites;
        update(turret, auto);
        check(controller.totalWrites == centeredWrites, "tracking cannot overwrite forced center");
        turret.stop();
        check(!controller.enabled[0] && !controller.enabled[1], "STOP disables both servo ports");
        int stoppedWrites = controller.totalWrites;
        update(turret, auto);
        check(controller.totalWrites == stoppedWrites, "tracking cannot re-enable a stopped turret");
        ServoTurretAim.SERVO2_TRIM = 0;
    }

    private static void update(ServoTurret turret, boolean auto) {
        if (auto) turret.updateAuto(ROBOT, new Velocity(0, 0, 0), GOAL, .5);
        else turret.update(ROBOT, GOAL, false);
    }

    private static void verifyPorts() {
        Controller controller = new Controller();
        ServoImplEx first = controller.servo(0);
        rejectDuplicate(first, first);
        rejectDuplicate(first, controller.servo(0));
        check(controller.totalWrites == 0, "duplicate mapping rejected before energizing either port");
        Controller otherHub = new Controller();
        new ServoTurret(first, otherHub.servo(0), true);
        near(controller.positions[0], .5, "same port number on first hub accepted");
        near(otherHub.positions[0], .5, "same port number on different hub accepted");
        check(controller.enabled[0] && otherHub.enabled[0], "constructor centers and enables both hubs");
    }

    /** TeleOp moving aim through the real ServoTurret: lead, still-deadband, bad data, tuning. */
    private static void verifyMovingLead() {
        double flight = ServoTurret.FLIGHT_TIME_S;
        double latency = ServoTurret.AIM_LATENCY_S;
        double filter = ServoTurret.VELOCITY_FILTER_S;
        try {
            ServoTurret.FLIGHT_TIME_S = 1.0;
            ServoTurret.AIM_LATENCY_S = 0;
            ServoTurret.VELOCITY_FILTER_S = 0; // deterministic: no smoothing against wall-clock time
            Controller controller = new Controller();
            ServoTurret turret = new ServoTurret(controller.servo(0), controller.servo(1), false);
            check(Double.isNaN(turret.speedInPerS()), "no speed before the first sample");

            turret.update(ROBOT, new Velocity(0, 20, 0), GOAL, false);
            near(turret.speedInPerS(), 20, "speed from field velocity");
            near(turret.leadDistanceIn(), Math.hypot(48, 20) - 48, "strafing lengthens the shot");
            check(controller.positions[0] > .5, "strafing left leads the turret clockwise");
            near(controller.positions[0], controller.positions[1], "moving-shot servo positions match");
            check(turret.status() == ServoTurretAim.Status.TRACKING, "moving aim tracks");

            turret.update(ROBOT, new Velocity(1, 0, 0), GOAL, false);
            near(turret.leadDistanceIn(), 0, "sensor-noise speed counts as standing still");
            turret.update(ROBOT, new Velocity(0, 0, Math.toRadians(2)), GOAL, false);
            near(turret.leadDistanceIn(), 0, "sensor-noise turn rate counts as standing still");

            int writes = controller.totalWrites;
            turret.update(ROBOT, new Velocity(Double.NaN, 0, 0), GOAL, false);
            check(controller.totalWrites == writes, "bad velocity holds the last command");
            check(turret.status() == ServoTurretAim.Status.INVALID_POSE, "bad velocity reported");
            check(Double.isNaN(turret.speedInPerS()), "bad velocity is not a speed");
            turret.update(ROBOT, (Velocity) null, GOAL, false);
            check(controller.totalWrites == writes, "missing velocity holds the last command");

            ServoTurret.FLIGHT_TIME_S = 2.45;
            ServoTurret.adjustFlightTime(.1);
            near(ServoTurret.FLIGHT_TIME_S, ServoTurret.MAX_FLIGHT_TIME_S, "flight time tuning upper limit");
            ServoTurret.FLIGHT_TIME_S = .25;
            ServoTurret.adjustFlightTime(-.1);
            near(ServoTurret.FLIGHT_TIME_S, ServoTurret.MIN_FLIGHT_TIME_S, "flight time tuning lower limit");
            ServoTurret.FLIGHT_TIME_S = Double.NaN;
            near(ServoTurret.flightTimeS(), 1.0, "invalid flight time falls back to 1 s");
        } finally {
            ServoTurret.FLIGHT_TIME_S = flight;
            ServoTurret.AIM_LATENCY_S = latency;
            ServoTurret.VELOCITY_FILTER_S = filter;
        }
    }

    private static void rejectDuplicate(ServoImplEx first, ServoImplEx second) {
        try {
            new ServoTurret(first, second, false);
            throw new AssertionError("duplicate servo ports accepted");
        } catch (IllegalArgumentException expected) {
            check(expected.getMessage().contains("different physical servo ports"), "clear mapping error");
        }
    }

    private static final class Controller {
        final boolean[] enabled = new boolean[6];
        final double[] positions = new double[6];
        final int[] positionsWritten = new int[6];
        final PwmControl.PwmRange[] ranges = new PwmControl.PwmRange[6];
        int totalWrites;
        final ServoControllerEx sdk = (ServoControllerEx) Proxy.newProxyInstance(
                ServoControllerEx.class.getClassLoader(), new Class<?>[]{ServoControllerEx.class},
                (proxy, method, args) -> {
                    String name = method.getName();
                    int port = args != null && args.length > 0 && args[0] instanceof Integer
                            ? (Integer) args[0] : 0;
                    switch (name) {
                        case "setServoType":
                        case "forgetLastKnownPosition": return null;
                        case "setServoPosition":
                            positions[port] = (Double) args[1];
                            positionsWritten[port]++;
                            totalWrites++;
                            return null;
                        case "setServoPwmEnable": enabled[port] = true; totalWrites++; return null;
                        case "setServoPwmDisable": enabled[port] = false; totalWrites++; return null;
                        case "isServoPwmEnabled": return enabled[port];
                        case "setServoPwmRange":
                            ranges[port] = (PwmControl.PwmRange) args[1]; totalWrites++; return null;
                        case "getServoPwmRange": return ranges[port];
                        case "getServoPosition": return positions[port];
                        case "getConnectionInfo": return "simulated hub";
                        default: throw new AssertionError("Unexpected controller call: " + name);
                    }
                });

        ServoImplEx servo(int port) { return new ServoImplEx(sdk, port, null); }
    }

    private static void near(double value, double expected, String message) {
        check(Double.isFinite(value) && Math.abs(value - expected) < 1e-7, message + ": " + value);
    }
    private static void check(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }
}
