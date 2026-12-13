package org.firstinspires.ftc.teamcode.roadrunner;

import com.acmerobotics.roadrunner.Curves;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TimeTurn;
import com.acmerobotics.roadrunner.Vector2dDual;

import java.lang.Math;

/**
 * The control law of {@link MecanumDriveEnhanced}, free of hardware so it runs (and is tested) offline.
 *
 * <p>Each {@link #update} takes the robot's pose and robot-frame velocity and returns the four wheel
 * VOLTAGES to apply (lf, lb, rb, rf), or null once the path is finished (then stop the wheels).
 * Phases: TRACK the re-timed trajectory on a lag-aware virtual clock, then CONVERGE onto the end pose
 * until settled or timed out (see MecanumDriveEnhanced for the reasoning).
 */
public final class EnhancedFollower {

    private final TimeTrajectory traj;
    private final TimeTurn turn;
    private final MecanumDriveEnhanced.EndMode endMode;
    private final MecanumDriveEnhanced.Params params;
    private final EnhancedProfile.Model model;
    private final MecanumKinematics kinematics;
    private final Pose2d endPose;
    private final double duration;

    private double clock = 0, projected = 0, convergeS = 0, elapsedS = 0;
    private boolean converging = false, finished = false;

    /** Last loop's values, for telemetry and reports. */
    public double lastLagS = 0, lastRate = 1, worstLagS = 0;
    public Pose2d lastTarget;

    public EnhancedFollower(TimeTrajectory traj, MecanumDriveEnhanced.EndMode endMode,
                            MecanumDriveEnhanced.Params params, EnhancedProfile.Model model, MecanumKinematics kinematics) {
        this.traj = traj;
        this.turn = null;
        this.endMode = endMode;
        this.params = params;
        this.model = model;
        this.kinematics = kinematics;
        this.endPose = traj.path.end(1).value();
        this.duration = traj.duration;
        this.lastTarget = traj.path.begin(1).value();
    }

    public EnhancedFollower(TimeTurn turn, MecanumDriveEnhanced.EndMode endMode,
                            MecanumDriveEnhanced.Params params, EnhancedProfile.Model model, MecanumKinematics kinematics) {
        this.traj = null;
        this.turn = turn;
        this.endMode = endMode;
        this.params = params;
        this.model = model;
        this.kinematics = kinematics;
        this.endPose = turn.get(turn.duration).value();
        this.duration = turn.duration;
        this.lastTarget = turn.beginPose;
    }

    /** A follower that only converges onto {@code target} (holdUntilSettled). */
    public static EnhancedFollower hold(Pose2d target, MecanumDriveEnhanced.EndMode mode, double maxS,
                                        MecanumDriveEnhanced.Params params, EnhancedProfile.Model model,
                                        MecanumKinematics kinematics) {
        return new EnhancedFollower(target, mode, maxS, params, model, kinematics);
    }

    private double holdMaxS = 0;

    private EnhancedFollower(Pose2d target, MecanumDriveEnhanced.EndMode mode, double maxS,
                             MecanumDriveEnhanced.Params params, EnhancedProfile.Model model, MecanumKinematics kinematics) {
        this.traj = null;
        this.turn = null;
        this.endMode = mode;
        this.params = params;
        this.model = model;
        this.kinematics = kinematics;
        this.endPose = target;
        this.duration = 0;
        this.lastTarget = target;
        this.converging = true;
        this.holdMaxS = maxS;
    }

    public boolean isFinished() {
        return finished;
    }

    public boolean isConverging() {
        return converging;
    }

    public double convergeSeconds() {
        return convergeS;
    }

    public double elapsedSeconds() {
        return elapsedS;
    }

    public Pose2d endPose() {
        return endPose;
    }

    /**
     * One control step. {@code dt}: seconds since the previous call (0 on the first). Returns wheel
     * volts {lf, lb, rb, rf}, or null when finished.
     */
    public double[] update(Pose2d pose, PoseVelocity2d vel, double dt) {
        if (finished) return null;
        dt = Math.max(0, Math.min(0.1, dt));
        elapsedS += dt;

        if (!converging) {
            Pose2dDual<Time> target;
            double rate = 1.0;
            if (traj != null) {
                projected = traj.path instanceof PivotChainPath
                        ? ((PivotChainPath) traj.path).project(pose, projected)
                        : Curves.project(traj.path, pose.position, projected);
                double robotT = traj.profile.inverse(Math.min(projected, traj.path.length()));
                double lag = clock - robotT;
                lastLagS = lag;
                worstLagS = Math.max(worstLagS, lag);
                boolean warp = endMode != MecanumDriveEnhanced.EndMode.NONE
                        && projected < traj.path.length() - params.noWarpLastIn;
                if (warp && lag > params.lagFreeS && params.lagSpanS > 0) {
                    rate = Math.max(params.minClockRate, 1.0 - (lag - params.lagFreeS) / params.lagSpanS);
                }
                clock = Math.min(duration, clock + dt * rate);
                DualNum<Time> sp = EnhancedProfile.at(traj.profile, clock);
                DualNum<Time> warped = new DualNum<>(new double[]{sp.get(0), sp.get(1) * rate, sp.get(2) * rate * rate});
                target = traj.path.get(sp.get(0), 3).reparam(warped);
            } else {
                clock = Math.min(duration, clock + dt);
                target = turn.get(clock);
            }
            lastRate = rate;
            lastTarget = target.value();
            if (clock < duration) return command(target, pose, vel);
            if (endMode == MecanumDriveEnhanced.EndMode.NONE) {
                finished = true;
                return null;
            }
            converging = true;
            convergeS = 0;
            return command(target, pose, vel);
        }

        convergeS += dt;
        double maxS = traj == null && turn == null ? holdMaxS : convergeMaxS(endMode, params);
        if (settled(endPose, pose, vel, endMode, params) || convergeS >= maxS) {
            finished = true;
            return null;
        }
        lastTarget = endPose;
        return command(Pose2dDual.constant(endPose, 3), pose, vel);
    }

    /** Feedforward + damped feedback toward {@code target}; wheel volts {lf, lb, rb, rf}. */
    public double[] command(Pose2dDual<Time> target, Pose2d pose, PoseVelocity2d measured) {
        Pose2d tv = target.value();
        double th = pose.heading.toDouble();
        double c = Math.cos(th), s = Math.sin(th);

        double vxW = target.position.x.get(1), vyW = target.position.y.get(1);
        double axW = target.position.x.get(2), ayW = target.position.y.get(2);
        DualNum<Time> w = target.heading.velocity();
        double omega = w.get(0), alpha = w.get(1);

        double vx = c * vxW + s * vyW, vy = -s * vxW + c * vyW;
        double ax = c * axW + s * ayW + omega * vy, ay = -s * axW + c * ayW - omega * vx;

        Pose2d err = tv.minusExp(pose);
        double ex = err.position.x, ey = err.position.y, eh = err.heading.toDouble();

        double cmdVx = vx + params.axialGain * ex + params.axialVelGain * (vx - measured.linearVel.x);
        double cmdVy = vy + params.lateralGain * ey + params.lateralVelGain * (vy - measured.linearVel.y);
        double cmdW = omega + params.headingGain * eh + params.headingVelGain * (omega - measured.angVel);

        MecanumKinematics.WheelVelocities<Time> wv = kinematics.inverse(new PoseVelocity2dDual<>(
                new Vector2dDual<>(new DualNum<Time>(new double[]{cmdVx, ax}), new DualNum<Time>(new double[]{cmdVy, ay})),
                new DualNum<Time>(new double[]{cmdW, alpha})));
        return new double[]{wheelVolts(wv.leftFront), wheelVolts(wv.leftBack), wheelVolts(wv.rightBack), wheelVolts(wv.rightFront)};
    }

    /** kS * blend(v) + kV * v + kA * a, with kS fading in over the first ksBlendWheelVel in/s. */
    private double wheelVolts(DualNum<Time> wheel) {
        double v = wheel.get(0), a = wheel.get(1);
        double blend = params.ksBlendWheelVel <= 0 ? 1 : Math.min(1, Math.abs(v) / params.ksBlendWheelVel);
        return model.kS * Math.signum(v) * blend + model.kV * v + model.kA * a;
    }

    public static boolean settled(Pose2d target, Pose2d pose, PoseVelocity2d vel,
                                  MecanumDriveEnhanced.EndMode mode, MecanumDriveEnhanced.Params p) {
        Pose2d err = target.minusExp(pose);
        double pos = err.position.norm(), head = Math.abs(Math.toDegrees(err.heading.toDouble()));
        double speed = vel.linearVel.norm(), turn = Math.abs(Math.toDegrees(vel.angVel));
        if (mode == MecanumDriveEnhanced.EndMode.SOFT) {
            return pos <= p.softPosTolIn && head <= p.softHeadingTolDeg
                    && speed <= p.softSpeedTolInS && turn <= p.softTurnTolDegS;
        }
        return pos <= p.precisePosTolIn && head <= p.preciseHeadingTolDeg
                && speed <= p.preciseSpeedTolInS && turn <= p.preciseTurnTolDegS;
    }

    public static double convergeMaxS(MecanumDriveEnhanced.EndMode mode, MecanumDriveEnhanced.Params p) {
        switch (mode) {
            case PRECISE:
                return p.preciseMaxS;
            case SOFT:
                return p.softMaxS;
            default:
                return 0;
        }
    }
}
