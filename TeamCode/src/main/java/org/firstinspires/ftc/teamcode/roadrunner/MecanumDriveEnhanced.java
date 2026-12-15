package org.firstinspires.ftc.teamcode.roadrunner;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TimeTurn;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveAutoKit;

import java.lang.Math;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.Predicate;

/**
 * Autonomous drive for speed AND accuracy, built on top of {@link MecanumDrive}.
 *
 * <p>It wraps an existing MecanumDrive (the one NGAutoOpMode.initAuto made) and shares its motors,
 * localizer, voltage sensor and {@code pose}: {@code base.pose} stays the single source of truth, so
 * HiveAutoKit, the park watchdog, PoseStorage and every subsystem keep working unchanged. Everything
 * about HOW the robot drives a path is new:
 *
 * <ol>
 *   <li><b>Motor-model profile</b> ({@link EnhancedProfile}). The stock profile asks for a fixed
 *   acceleration at every speed and brakes no harder than it accelerates. Measured on this robot's own
 *   feedforward (kS/kV/kA) the BIOBUZZ legs needed 18-20 V at their peak - more than the battery has -
 *   so the robot fell behind its target, then had to catch up and correct at the end. The new
 *   profile accelerates as hard as the voltage left after back-EMF allows, brakes late and hard
 *   (the back-EMF helps when slowing down, limited by motor current and wheel traction), and never
 *   asks the wheels for more than they can give.</li>
 *   <li><b>Lag-aware clock.</b> The target moves along the path on a virtual clock that slows down when
 *   the robot falls behind it (measured by projecting the robot onto the path). The target can never
 *   run away from the robot, so there is no big error to correct at the end of a path.</li>
 *   <li><b>Damped controller.</b> Road Runner's holonomic controller with velocity (D) gains on, so the
 *   heading and position corrections are damped instead of ringing.</li>
 *   <li><b>No static-friction chatter.</b> The feedforward's kS term is a step at zero wheel speed: with
 *   a small correction flipping sign around zero it toggled ~8% power each loop, which is the
 *   "heading shake" at every stop. kS now fades in over the first {@link Params#ksBlendWheelVel} in/s
 *   of commanded wheel speed.</li>
 *   <li><b>Converge, then stop.</b> A Road Runner trajectory used to end on TIME, wherever the robot was,
 *   and cut the wheels to zero. Each path now ends with a short convergence onto its final pose that
 *   finishes as soon as position, heading AND velocity are inside tolerance (Pedro Pathing's end
 *   constraints), with a timeout. {@link EndMode} chooses how strict.</li>
 *   <li><b>Shorter loops.</b> The battery voltage (a hub round trip the bulk read does not cover) is
 *   read every {@link Params#voltagePeriodS} instead of every loop.</li>
 * </ol>
 *
 * <p>Build paths with {@link #actionBuilder(Pose2d, EndMode)} exactly like MecanumDrive's builder.
 * Velocity constraints passed to the builder still apply (a slow intake zone stays slow); acceleration
 * is planned by the motor model, so pass {@link #accel()}. Markers placed with afterTime/afterDisp are
 * timed on the stock profile, so trigger mechanisms on the robot's pose instead
 * ({@link #whenPose}).
 */
@Config
public final class MecanumDriveEnhanced {

    /** How strictly a path must end. */
    public enum EndMode {
        /** Shooting poses: converge to tight position / heading / velocity tolerances. */
        PRECISE,
        /** Intermediate stops (e.g. a FLOWER, where a press takes over): looser and shorter. */
        SOFT,
        /**
         * End on time like stock Road Runner (no convergence, no clock slow-down), then stop the
         * wheels. For paths that end in contact, e.g. pushing into the GARDEN corner.
         */
        NONE
    }

    public static class Params {
        /** Multiplies MecanumDrive's track width (planning AND feedforward). From EnhancedDriveCalibration. */
        public double trackWidthScale = 1.0;
        /** Multiplies MecanumDrive's lateral multiplier (planning AND feedforward). From EnhancedDriveCalibration. */
        public double lateralScale = 1.0;

        /** Hard cap on any wheel's speed, in/s (the voltage budget usually binds first). */
        public double maxWheelVel = 72;
        /** Wheel acceleration before slipping, in/s^2. */
        public double maxWheelAccel = 140;
        /** Wheel deceleration before slipping, in/s^2. */
        public double maxWheelDecel = 160;
        /** Robot acceleration along the path cap, in/s^2. */
        public double maxPathAccel = 130;
        /** Robot deceleration along the path cap, in/s^2. */
        public double maxPathDecel = 140;
        /** Centripetal acceleration cap through curves, in/s^2. */
        public double maxCentripetalAccel = 160;
        /** Turning speed cap, rad/s. */
        public double maxAngVel = 4.5;
        /**
         * Turn-in-place angular acceleration, rad/s^2. 12 = maxWheelAccel (140 in/s^2) over the ~11.6 in
         * track width, so a pivot asks the wheels for no more than a straight launch does.
         */
        public double maxAngAccel = 12.0;
        /** Fraction of the loaded battery voltage the plan may use (the rest is headroom for feedback). */
        public double driveVoltageFraction = 0.93;
        /** Braking current budget, fraction of stall current (see EnhancedProfile.Model). */
        public double brakeCurrentFraction = 1.0;
        /** Expected battery sag under drive load, subtracted from the voltage read in INIT, VOLTS. */
        public double voltageSagV = 0.7;
        /** The planning voltage is clamped to this range, VOLTS. */
        public double minPlanVoltage = 10.8, maxPlanVoltage = 12.6;
        /** Profile sample spacing, INCHES. */
        public double resolution = 0.25;

        /** Position gains, 1/s (Road Runner HolonomicController). */
        public double axialGain = 5.0, lateralGain = 6.5, headingGain = 5.0;
        /** Velocity (damping) gains - 0 in MecanumDrive, which is why its stops rang. */
        public double axialVelGain = 0.15, lateralVelGain = 0.15, headingVelGain = 0.30;
        /**
         * Pivot chains ({@link #pivotChain}): a pivot runs in place at full rate, and at most its last
         * this-many degrees are finished while the robot rolls off down the next path (a tank-style
         * roll-out: no wheel speed step, so no slow-down at the join). Same for a path into a pivot. DEGREES.
         */
        public double pivotBlendDeg = 20.0;
        /** ...and at most this many inches of the path are rolled while that happens, INCHES (~track width x angle). */
        public double pivotBlendIn = 4.0;

        /** kS fades in linearly up to this commanded wheel speed, in/s (removes the zero-speed step). */
        public double ksBlendWheelVel = 2.0;

        /** The virtual clock runs at full speed while the robot is at most this far behind, SECONDS. */
        public double lagFreeS = 0.06;
        /** ... and slows linearly to minClockRate over this much more lag, SECONDS. */
        public double lagSpanS = 0.25;
        /** Slowest the virtual clock may run (bounds how long a blocked path can take). */
        public double minClockRate = 0.35;
        /**
         * Inside this many inches of a path's end the clock runs at full speed again: that is where a
         * FLOWER or the wall is touched on purpose, and the end convergence handles what is left.
         */
        public double noWarpLastIn = 3.0;

        /** PRECISE end: position / heading / speed / turn-rate tolerances and timeout. */
        public double precisePosTolIn = 0.5, preciseHeadingTolDeg = 1.0, preciseSpeedTolInS = 2.0,
                preciseTurnTolDegS = 6.0, preciseMaxS = 0.6;
        /** SOFT end: same, looser. */
        public double softPosTolIn = 1.0, softHeadingTolDeg = 2.5, softSpeedTolInS = 6.0,
                softTurnTolDegS = 20.0, softMaxS = 0.12;

        /** Battery voltage is re-read at most this often, SECONDS. */
        public double voltagePeriodS = 0.2;
        /** Draw the target/robot on the Dashboard field every this many loops (drawing allocates). */
        public int drawEveryLoops = 3;
        /** Log one line per finished path (planned vs actual time, lag, end error) to the RC log. */
        public boolean logPaths = true;
    }

    public static Params PARAMS = new Params();

    public final MecanumDrive base;
    private EnhancedProfile.Model model;
    private MecanumKinematics kinematics;
    private final List<String> reports = Collections.synchronizedList(new ArrayList<>());

    private double cachedVoltage = 12.0;
    private long voltageNanos = 0;

    public MecanumDriveEnhanced(MecanumDrive base) {
        this.base = base;
        rebuildModel();
    }

    /**
     * Re-reads the battery and the Params into the planning model. Called by the constructor; call it
     * again after changing Params from the Dashboard, BEFORE building paths.
     */
    public void rebuildModel() {
        double tw = MecanumDrive.PARAMS.inPerTick * MecanumDrive.PARAMS.trackWidthTicks * PARAMS.trackWidthScale;
        double lat = MecanumDrive.PARAMS.inPerTick / MecanumDrive.PARAMS.lateralInPerTick * PARAMS.lateralScale;
        kinematics = new MecanumKinematics(tw, lat);
        EnhancedProfile.Model m = new EnhancedProfile.Model();
        m.trackWidthIn = tw;
        m.lateralMultiplier = lat;
        m.kS = MecanumDrive.PARAMS.kS;
        m.kV = MecanumDrive.PARAMS.kV / MecanumDrive.PARAMS.inPerTick;
        m.kA = Math.max(1e-6, MecanumDrive.PARAMS.kA / MecanumDrive.PARAMS.inPerTick);
        m.voltage = planVoltage(readVoltageNow());
        m.driveVoltageFraction = PARAMS.driveVoltageFraction;
        m.brakeCurrentFraction = PARAMS.brakeCurrentFraction;
        m.maxWheelVel = PARAMS.maxWheelVel;
        m.maxWheelAccel = PARAMS.maxWheelAccel;
        m.maxWheelDecel = PARAMS.maxWheelDecel;
        m.maxPathAccel = PARAMS.maxPathAccel;
        m.maxPathDecel = PARAMS.maxPathDecel;
        m.maxCentripetalAccel = PARAMS.maxCentripetalAccel;
        m.maxAngVel = PARAMS.maxAngVel;
        m.resolution = PARAMS.resolution;
        model = m;
    }

    /** The voltage paths are planned for, from a battery reading. */
    public static double planVoltage(double battery) {
        return Math.max(PARAMS.minPlanVoltage, Math.min(PARAMS.maxPlanVoltage, battery - PARAMS.voltageSagV));
    }

    public EnhancedProfile.Model model() {
        return model;
    }

    public MecanumKinematics kinematics() {
        return kinematics;
    }

    // =============================================================================================
    // Pose / hardware (shared with the base drive)
    // =============================================================================================

    public Pose2d pose() {
        return base.pose;
    }

    public void setPose(Pose2d pose) {
        base.pose = pose;
    }

    /** Updates base.pose from the localizer; returns the robot-frame velocity. */
    public PoseVelocity2d updatePoseEstimate() {
        return base.updatePoseEstimate();
    }

    private double readVoltageNow() {
        try {
            return base.voltageSensor.getVoltage();
        } catch (RuntimeException e) {
            return 12.0;
        }
    }

    /** Battery voltage, re-read at most every Params.voltagePeriodS. */
    public double voltage() {
        long now = System.nanoTime();
        if (voltageNanos == 0 || (now - voltageNanos) / 1e9 >= PARAMS.voltagePeriodS) {
            double v = readVoltageNow();
            if (v > 5) cachedVoltage = v;
            voltageNanos = now;
        }
        return cachedVoltage;
    }

    public void stop() {
        base.setWheelPowers(0, 0, 0, 0);
    }

    // =============================================================================================
    // Constraints and builder
    // =============================================================================================

    /** Velocity constraint for builder calls: the wheel speed cap and the turn-rate cap. */
    public VelConstraint vel() {
        return new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(model.cruiseWheelVel()),
                new AngularVelConstraint(PARAMS.maxAngVel)));
    }

    /** {@link #vel()} capped at {@code inPerS} wherever {@code zone} holds (e.g. an intake sweep). */
    public VelConstraint slowZone(Predicate<Pose2d> zone, double inPerS) {
        VelConstraint v = vel();
        return (robotPose, path, disp) -> {
            double fast = v.maxRobotVel(robotPose, path, disp);
            return zone.test(robotPose.value()) ? Math.min(fast, inPerS) : fast;
        };
    }

    /**
     * Acceleration constraint for builder calls. Deliberately loose: the real acceleration plan is the
     * motor model's ({@link EnhancedProfile}); a tighter constraint passed instead still applies.
     */
    public AccelConstraint accel() {
        return new ProfileAccelConstraint(-1000, 1000);
    }

    public TurnConstraints turnConstraints() {
        return new TurnConstraints(PARAMS.maxAngVel, -PARAMS.maxAngAccel, PARAMS.maxAngAccel);
    }

    public TrajectoryActionBuilder actionBuilder(Pose2d beginPose) {
        return actionBuilder(beginPose, EndMode.PRECISE);
    }

    public TrajectoryActionBuilder actionBuilder(Pose2d beginPose, EndMode end) {
        return new TrajectoryActionBuilder(
                turn -> new TurnAction(turn, end),
                traj -> new FollowAction(EnhancedProfile.retime(traj, model), end),
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                beginPose, 0.0,
                turnConstraints(), vel(), accel());
    }

    /**
     * Starts a pivot chain at {@code start}: paths built with {@link #actionBuilder} are added in order
     * with {@link PivotChain#then}, a pivot is implied wherever the heading changes (start pose to a
     * path, path to path, last path to {@link PivotChain#endHeading}), and the whole chain is followed
     * as ONE motion timed by the motor-model profile: pivot and drive with no stop between them.
     */
    public PivotChain pivotChain(Pose2d start, EndMode end) {
        return new PivotChain(start, end);
    }

    public final class PivotChain {
        private final PivotChainPath.Builder builder;
        private final EndMode end;

        private PivotChain(Pose2d start, EndMode end) {
            this.builder = new PivotChainPath.Builder(start, model.trackWidthIn,
                    Math.toRadians(PARAMS.pivotBlendDeg), PARAMS.pivotBlendIn);
            this.end = end;
        }

        /** Appends the (single) path of {@code built}, an action from {@link #actionBuilder}. */
        public PivotChain then(Action built) {
            return then(built, null);
        }

        /** As {@link #then(Action)}, with a speed cap on that path (e.g. a {@link #slowZone}). */
        public PivotChain then(Action built, VelConstraint cap) {
            builder.then(onlyPath(built), cap);
            return this;
        }

        /** As {@link #then(Action, VelConstraint)}, rolling at most {@code maxBlendIn} inches of this path while its pivots finish. */
        public PivotChain then(Action built, VelConstraint cap, double maxBlendIn) {
            builder.then(onlyPath(built), cap, maxBlendIn);
            return this;
        }

        /** Ends the chain with a pivot to {@code headingRad}. */
        public PivotChain endHeading(double headingRad) {
            builder.endHeading(headingRad);
            return this;
        }

        public FollowAction build() {
            return new FollowAction(EnhancedProfile.retimeChain(builder.build(), model), end);
        }
    }

    private static PosePath onlyPath(Action built) {
        List<Action> flat = new ArrayList<>();
        flatten(built, flat);
        PosePath path = null;
        for (Action a : flat) {
            if (a instanceof FollowAction) {
                if (path != null) throw new IllegalArgumentException("pivot chain: the built action holds more than one path");
                path = ((FollowAction) a).timeTrajectory.path;
            } else if (a instanceof TurnAction) {
                throw new IllegalArgumentException("pivot chain: give headings with the chain, not turns in the builder");
            }
        }
        if (path == null) throw new IllegalArgumentException("pivot chain: the built action holds no path");
        return path;
    }

    // =============================================================================================
    // Control (the law itself lives in EnhancedFollower, so it is tested offline)
    // =============================================================================================

    private int loopCount = 0;

    /** Applies wheel volts {lf, lb, rb, rf}, voltage compensated, scaled down together if any exceeds 1. */
    private void applyVolts(double[] volts) {
        double v = voltage();
        double lf = volts[0] / v, lb = volts[1] / v, rb = volts[2] / v, rf = volts[3] / v;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lb)), Math.max(Math.abs(rb), Math.abs(rf))));
        base.setWheelPowers(lf / max, lb / max, rb / max, rf / max);
    }

    private void draw(TelemetryPacket p, Pose2d target, double[] xs, double[] ys) {
        if (PARAMS.drawEveryLoops <= 0 || (loopCount++ % PARAMS.drawEveryLoops) != 0) return;
        Canvas c = p.fieldOverlay();
        if (xs != null) {
            c.setStroke("#4CAF50FF");
            c.setStrokeWidth(1);
            c.strokePolyline(xs, ys);
        }
        c.setStroke("#4CAF50");
        Drawing.drawRobot(c, target);
        c.setStroke("#3F51B5");
        Drawing.drawRobot(c, base.pose);
    }

    private void report(String line) {
        reports.add(line);
        while (reports.size() > 20) reports.remove(0);
        if (PARAMS.logPaths) RobotLog.ii("DriveEnhanced", line);
    }

    /** One line per finished path (planned vs actual, worst lag, end error). Newest last. */
    public List<String> reports() {
        synchronized (reports) {
            return new ArrayList<>(reports);
        }
    }

    /** Runs an EnhancedFollower on the robot: one update per loop, wheels stopped when it finishes. */
    private abstract class Runner implements Action {
        private EnhancedFollower follower;
        private long lastNanos = -1;
        private boolean done = false;

        abstract EnhancedFollower make();

        void onFinish(EnhancedFollower f) {
        }

        double[] xs() {
            return null;
        }

        double[] ys() {
            return null;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket p) {
            if (done) return false;
            long now = System.nanoTime();
            if (follower == null) follower = make();
            double dt = lastNanos < 0 ? 0 : (now - lastNanos) / 1e9;
            lastNanos = now;
            PoseVelocity2d vel = updatePoseEstimate();
            double[] volts = follower.update(base.pose, vel, dt);
            if (volts == null) {
                stop();
                done = true;
                onFinish(follower);
                return false;
            }
            applyVolts(volts);
            p.put("follow lag (s)", follower.lastLagS);
            p.put("follow clock rate", follower.lastRate);
            Pose2d err = follower.lastTarget.minusExp(base.pose);
            p.put("follow error (in)", err.position.norm());
            p.put("follow heading error (deg)", Math.toDegrees(err.heading.toDouble()));
            draw(p, follower.lastTarget, xs(), ys());
            return true;
        }
    }

    // =============================================================================================
    // Actions
    // =============================================================================================

    /** Follows a re-timed trajectory on the lag-aware clock, then converges onto its end pose. */
    public final class FollowAction extends Runner {
        public final TimeTrajectory timeTrajectory;
        public final EndMode endMode;
        private final double[] xs, ys;

        public FollowAction(TimeTrajectory t, EndMode endMode) {
            timeTrajectory = t;
            this.endMode = endMode;
            int n = Math.max(2, (int) Math.ceil(t.path.length() / 2));
            xs = new double[n];
            ys = new double[n];
            for (int i = 0; i < n; i++) {
                Pose2d q = t.path.get(t.path.length() * i / (n - 1), 1).value();
                xs[i] = q.position.x;
                ys[i] = q.position.y;
            }
        }

        @Override
        EnhancedFollower make() {
            return new EnhancedFollower(timeTrajectory, endMode, PARAMS, model, kinematics);
        }

        @Override
        double[] xs() {
            return xs;
        }

        @Override
        double[] ys() {
            return ys;
        }

        @Override
        void onFinish(EnhancedFollower f) {
            Pose2d err = f.endPose().minusExp(base.pose);
            report(String.format("path %.1f in: planned %.2f s, took %.2f s (converge %.2f), worst lag %.2f s, end %.2f in / %.1f deg",
                    timeTrajectory.path.length(), timeTrajectory.duration, f.elapsedSeconds(), f.convergeSeconds(),
                    f.worstLagS, err.position.norm(), Math.toDegrees(err.heading.toDouble())));
        }

        @Override
        public void preview(@NonNull Canvas c) {
            c.setStroke("#4CAF507A");
            c.setStrokeWidth(1);
            c.strokePolyline(xs, ys);
        }
    }

    /** Turn in place on Road Runner's turn profile with the same controller and end convergence. */
    public final class TurnAction extends Runner {
        public final TimeTurn turn;
        public final EndMode endMode;

        public TurnAction(TimeTurn turn, EndMode endMode) {
            this.turn = turn;
            this.endMode = endMode;
        }

        @Override
        EnhancedFollower make() {
            return new EnhancedFollower(turn, endMode, PARAMS, model, kinematics);
        }
    }

    /**
     * Holds {@code target} until settled to the {@code mode} tolerances or {@code maxS} passes, then
     * stops the wheels. Replaces MecanumDrive.settleTo.
     */
    public Action holdUntilSettled(Pose2d target, EndMode mode, double maxS) {
        return new Runner() {
            @Override
            EnhancedFollower make() {
                return EnhancedFollower.hold(target, mode, maxS, PARAMS, model, kinematics);
            }
        };
    }

    /**
     * Waits until {@code condition} holds for the robot's pose (or {@code maxS} passes), then runs
     * {@code action}. Put it in a ParallelAction next to a path to trigger a mechanism at a place
     * rather than at a time (the profile timing is not the stock one, so time markers drift).
     */
    public Action whenPose(Predicate<Pose2d> condition, double maxS, Action action) {
        return new SequentialAction(HiveAutoKit.waitUntil(() -> condition.test(base.pose), maxS), action);
    }

    // =============================================================================================
    // Planning helpers (work on prebuilt actions, offline too)
    // =============================================================================================

    /** Planned motion time of an action tree of FollowActions / TurnActions / sleeps (and stock ones). */
    public static double motionTime(Action a) {
        if (a instanceof SequentialAction) {
            double t = 0;
            for (Action c : ((SequentialAction) a).getInitialActions()) t += motionTime(c);
            return t;
        } else if (a instanceof ParallelAction) {
            double t = 0;
            for (Action c : ((ParallelAction) a).getInitialActions()) t = Math.max(t, motionTime(c));
            return t;
        } else if (a instanceof FollowAction) {
            return ((FollowAction) a).timeTrajectory.duration;
        } else if (a instanceof TurnAction) {
            return ((TurnAction) a).turn.duration;
        } else if (a instanceof SleepAction) {
            return ((SleepAction) a).getDt();
        }
        return HiveAutoKit.motionTime(a);
    }

    /**
     * Planned time from the start of {@code a} until the robot first satisfies {@code where}, or the
     * whole motion time if it never does. Only the first-level sequence of paths/sleeps is searched.
     */
    public static double timeUntil(Action a, Predicate<Pose2d> where) {
        List<Action> seq = new ArrayList<>();
        flatten(a, seq);
        double t = 0;
        for (Action c : seq) {
            if (c instanceof FollowAction) {
                TimeTrajectory tt = ((FollowAction) c).timeTrajectory;
                for (double x = 0; x <= tt.duration; x += 0.01) {
                    if (where.test(tt.get(x).value())) return t + x;
                }
                t += tt.duration;
            } else {
                t += motionTime(c);
            }
        }
        return t;
    }

    /**
     * Planned pose {@code t} seconds after the start of {@code a} (the end pose past its end). Only
     * the first-level sequence of paths/sleeps is searched, as {@link #timeUntil}.
     */
    public static Pose2d poseAtTime(Action a, double t) {
        List<Action> seq = new ArrayList<>();
        flatten(a, seq);
        Pose2d last = null;
        double start = 0;
        for (Action c : seq) {
            if (c instanceof FollowAction) {
                TimeTrajectory tt = ((FollowAction) c).timeTrajectory;
                if (t <= start + tt.duration) return tt.get(Math.max(0, t - start)).value();
                last = tt.get(tt.duration).value();
                start += tt.duration;
            } else {
                start += motionTime(c);
            }
        }
        return last;
    }

    private static void flatten(Action a, List<Action> out) {
        if (a instanceof SequentialAction) {
            for (Action c : ((SequentialAction) a).getInitialActions()) flatten(c, out);
        } else if (a instanceof ParallelAction) {
            Action longest = null;
            double best = -1;
            for (Action c : ((ParallelAction) a).getInitialActions()) {
                double m = motionTime(c);
                if (m > best) {
                    best = m;
                    longest = c;
                }
            }
            if (longest != null) flatten(longest, out);
        } else {
            out.add(a);
        }
    }

    /** Every pose along the paths / turns of an action tree (stock actions included). */
    public static List<Pose2d> pathPoses(Action a) {
        List<Pose2d> out = new ArrayList<>();
        collect(a, out);
        return out;
    }

    private static void collect(Action a, List<Pose2d> out) {
        if (a instanceof SequentialAction) {
            for (Action c : ((SequentialAction) a).getInitialActions()) collect(c, out);
        } else if (a instanceof ParallelAction) {
            for (Action c : ((ParallelAction) a).getInitialActions()) collect(c, out);
        } else if (a instanceof FollowAction) {
            HiveAutoKit.samplePath(((FollowAction) a).timeTrajectory.path, out);
        } else if (a instanceof TurnAction) {
            TimeTurn t = ((TurnAction) a).turn;
            for (double s = 0; s < t.duration; s += 0.02) out.add(t.get(s).value());
            out.add(t.get(t.duration).value());
        } else {
            out.addAll(HiveAutoKit.pathPoses(a));
        }
    }

    /** Smallest gap between the robot's footprint and the HIVE frame along an action's paths, INCHES. */
    public static double hiveGap(Action a) {
        double min = Double.MAX_VALUE;
        for (Pose2d p : pathPoses(a)) min = Math.min(min, HiveAutoKit.footprintGap(p));
        return min;
    }
}
