package org.firstinspires.ftc.teamcode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;

/** Position-reset checks using the real wrapper and a simulated Pinpoint data source. */
public final class FieldLocalizerTest {
    private static int checks;

    public static void main(String[] args) {
        FakeLocalizer source = new FakeLocalizer();
        AtomicReference<DeviceStatus> status = new AtomicReference<>(DeviceStatus.READY);
        AtomicLong clock = new AtomicLong(1);
        FieldLocalizer localizer = new FieldLocalizer(source, status::get, clock::get);
        Pose start = RedGoalDistance.startingPose();
        near(start.x(), 57, "starting X");
        near(start.y(), 7, "starting Y");
        near(start.heading(), Math.PI, "starting heading in radians");

        source.nextPose = new Pose(90, 50, 0.4);
        source.nextVelocity = new Velocity(10, 20, 0.5);
        localizer.update();
        check(localizer.isReady(), "ready before driver reset");
        localizer.setPose(start);
        check(source.writes == 1 && source.recalibrations == 0, "reset writes pose without recalibration");
        pose(localizer.state().pose(), start, "reset immediately anchors internal state");
        near(localizer.state().velocity().vx, 0, "reset clears old X velocity");
        near(localizer.state().velocity().vy, 0, "reset clears old Y velocity");
        near(localizer.state().velocity().omega, 0, "reset clears old turn rate");
        check(!localizer.isReady(), "old sensor sample cannot be used after reset");
        // Source still has its pre-reset cached sample until the next sensor read.
        near(source.state().pose().x(), 90, "test source retains old cached sample");
        localizer.update();
        check(localizer.isReady(), "fresh post-reset read resumes tracking");
        pose(localizer.state().pose(), start, "position readback matches reset");
        for (int i = 0; i < 5; i++) localizer.update();
        check(source.writes == 1, "normal loops do not continually re-anchor");

        source.nextPose = new Pose(60, 10, 3.0);
        localizer.update();
        pose(localizer.state().pose(), source.nextPose, "motion tracked after reset");
        localizer.setPose(start);
        localizer.update();
        check(source.writes == 2, "second deliberate reset writes once");
        pose(localizer.state().pose(), start, "second reset restores start");

        status.set(DeviceStatus.CALIBRATING);
        localizer.setPose(start);
        localizer.update();
        check(source.writes == 2 && !localizer.isReady(), "reset waits while Pinpoint calibrates");
        status.set(DeviceStatus.READY);
        localizer.update();
        check(source.writes == 3 && !localizer.isReady(), "queued reset discards read before position write");
        localizer.update();
        check(localizer.isReady(), "queued reset becomes ready after fresh read");
        check(source.recalibrations == 0, "pose resets never trigger IMU recalibration");

        source.failNextWrite = true;
        localizer.setPose(start);
        check(!localizer.isReady(), "failed position write is not accepted");
        localizer.update();
        check(!localizer.isReady(), "retried position write still needs fresh read");
        localizer.update();
        check(localizer.isReady(), "position write retry recovers");
        pose(localizer.state().pose(), start, "retried anchor retained");

        clock.addAndGet(250_000_001L);
        check(!localizer.isReady(), "stale samples unavailable to aim and shot fit");
        localizer.update();
        check(localizer.isReady(), "fresh read restores availability");
        source.failRead = true;
        localizer.update();
        check(!localizer.isReady(), "sensor error holds position but invalidates tracking");
        source.failRead = false;
        source.nextVelocity = new Velocity(Double.NaN, 0, 0);
        localizer.update();
        check(!localizer.isReady(), "invalid sample cannot become ready after reset");
        source.nextVelocity = Velocity.zero();
        localizer.update();
        check(localizer.isReady(), "valid data recovers after fault");
        strafeCorrection();
        System.out.println("FieldLocalizer: " + checks + " checks passed");
    }

    /** Strafe pod reads 20 in for a real 109 in strafe; forward pod is accurate. */
    private static void strafeCorrection() {
        double k = 109.0 / 20.0;
        double podForward = -5.5;
        FakeLocalizer source = new FakeLocalizer();
        FieldLocalizer localizer = new FieldLocalizer(source, () -> DeviceStatus.READY, () -> 1L,
                k, podForward);
        localizer.setPose(new Pose(0, 0, 0));
        localizer.update();

        source.nextPose = new Pose(0, 20, 0);
        source.nextVelocity = new Velocity(0, 10, 0);
        localizer.update();
        pose(localizer.state().pose(), new Pose(0, 109, 0), "reported 20 in strafe becomes 109 in");
        near(localizer.state().velocity().vy, 10 * k, "strafe velocity scaled");

        source.nextPose = new Pose(48, 20, 0);
        source.nextVelocity = new Velocity(30, 0, 0);
        localizer.update();
        pose(localizer.state().pose(), new Pose(48, 109, 0), "forward motion unchanged");
        near(localizer.state().velocity().vx, 30, "forward velocity unchanged");

        // Facing +90 deg, robot-left is field -X: strafe scales along field X, forward does not.
        localizer.setPose(new Pose(0, 0, Math.PI / 2));
        localizer.update();
        source.nextPose = new Pose(-20, 10, Math.PI / 2);
        localizer.update();
        pose(localizer.state().pose(), new Pose(-109, 10, Math.PI / 2), "rotated strafe scales robot-left only");

        // Turning in place: the under-counting pod makes the Pinpoint drift sideways by
        // d*turn*(1/k - 1); the correction must cancel that so the robot stays put.
        localizer.setPose(new Pose(0, 0, 0));
        localizer.update();
        double heading = 0;
        for (int i = 0; i < 40; i++) {
            double turn = Math.PI / 20;
            double mid = heading + turn / 2;
            double reportedStrafe = podForward * turn / k - podForward * turn;
            Pose last = source.nextPose;
            heading += turn;
            source.nextPose = new Pose(last.x() - reportedStrafe * Math.sin(mid),
                    last.y() + reportedStrafe * Math.cos(mid), Math.atan2(Math.sin(heading), Math.cos(heading)));
            source.nextVelocity = new Velocity(0, 0, 1.0);
            localizer.update();
            Pose p = localizer.state().pose();
            check(Math.hypot(p.x(), p.y()) < 1e-9, "spin in place stays put, step " + i);
        }
    }

    private static final class FakeLocalizer implements Localizer {
        Pose nextPose = new Pose(0, 0, 0);
        Velocity nextVelocity = Velocity.zero();
        MotionState cached = MotionState.zero();
        int writes, recalibrations;
        boolean failNextWrite, failRead;
        @Override public void setPose(Pose pose) {
            if (failNextWrite) { failNextWrite = false; throw new IllegalStateException("simulated write error"); }
            nextPose = pose;
            nextVelocity = Velocity.zero();
            writes++;
        }
        @Override public void update() {
            if (failRead) throw new IllegalStateException("simulated sensor error");
            cached = MotionState.ofVelocity(nextPose, nextVelocity);
        }
        @Override public MotionState state() { return cached; }
        @Override public void reset() { recalibrations++; }
    }
    private static void pose(Pose actual, Pose expected, String message) {
        near(actual.x(), expected.x(), message + " X");
        near(actual.y(), expected.y(), message + " Y");
        near(actual.heading(), expected.heading(), message + " heading");
    }
    private static void near(double actual, double expected, String message) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) < 1e-8, message);
    }
    private static void check(boolean pass, String message) {
        checks++;
        if (!pass) throw new AssertionError(message);
    }
}
