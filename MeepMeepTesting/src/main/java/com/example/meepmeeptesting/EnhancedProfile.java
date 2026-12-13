package com.example.meepmeeptesting;

// Copy of TeamCode roadrunner/EnhancedProfile.java (the motor-model re-timing used by MecanumDriveEnhanced) so
// MeepMeep shows the enhanced auto with its real timing. Keep in sync: only this package line and comment differ.

import com.acmerobotics.roadrunner.DisplacementProfile;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeProfile;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.Vector2d;

import java.lang.Math;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleUnaryOperator;

/**
 * Motor-model motion profile for a mecanum drive (used by {@link MecanumDriveEnhanced}).
 *
 * <p>Road Runner's stock profile limits path acceleration with one constant, the same for speeding
 * up and slowing down, at every speed. A DC motor cannot do that: the voltage left for accelerating
 * shrinks as the wheel speeds up (back-EMF, modelled by kV), so near top speed the stock profile asks
 * for more acceleration than the battery can give. The robot falls behind, the feedback piles up, and
 * it arrives late and has to correct (overshoot / heading shake). Slowing down is the opposite: the
 * back-EMF helps, so a robot can brake much harder than it can accelerate.
 *
 * <p>This profile is time-optimal for the measured feedforward model instead. At every sample along
 * the path it works out, for EACH wheel, the wheel speed and wheel acceleration the path needs
 * (including the extra wheel acceleration of turning and curving), and keeps
 * {@code kS + kV*v + kA*a} inside the voltage the battery can deliver (minus headroom for feedback)
 * when speeding up, and keeps the braking CURRENT (applied voltage minus back-EMF) inside a budget
 * when slowing down (the reason Pedro Pathing caps maxBrakingPower: reverse voltage on a fast wheel
 * draws more than stall current). Traction limits per
 * wheel, a centripetal limit and an angular-speed limit come on top. A forward pass (fastest
 * acceleration) and a backward pass (latest braking) give the profile.
 *
 * <p>It never plans faster than the stock Road Runner profile the builder made: every velocity
 * constraint given to the builder (e.g. a slow intake zone) still holds, because the stock profile is
 * used as an upper envelope.
 *
 * <p>Pure Road Runner core: no Android classes, so the same file runs offline and in MeepMeep (a copy
 * lives in MeepMeepTesting - keep them in sync).
 */
public final class EnhancedProfile {

    /** The drive model and limits. All lengths in INCHES, voltages in VOLTS. */
    public static final class Model {
        /** Road Runner kinematics track width (inPerTick * trackWidthTicks). */
        public double trackWidthIn;
        /** Road Runner kinematics lateral multiplier (inPerTick / lateralInPerTick). */
        public double lateralMultiplier;
        /** Static friction, VOLTS. */
        public double kS;
        /** VOLTS per (in/s) of wheel speed. */
        public double kV;
        /** VOLTS per (in/s^2) of wheel acceleration. */
        public double kA;
        /** Battery voltage the plan may use while the motors are loaded, VOLTS. */
        public double voltage;
        /** Fraction of {@link #voltage} the plan may use (the rest is kept for feedback). */
        public double driveVoltageFraction;
        /**
         * Braking current limit, as a fraction of the motor's stall current (1 = stall). A motor's
         * current follows (applied voltage - back-EMF), so reverse voltage on a FAST wheel draws far
         * more than stall current (Pedro Pathing caps this with maxBrakingPower for the same reason);
         * reversing a slow wheel is harmless. The plan keeps |applied - kV*speed| inside
         * this fraction of the battery voltage.
         */
        public double brakeCurrentFraction;
        /** Hard cap on any wheel's speed, in/s. */
        public double maxWheelVel;
        /** Most any wheel may speed up before it slips, in/s^2. */
        public double maxWheelAccel;
        /** Most any wheel may slow down before it slips, in/s^2 (positive number). */
        public double maxWheelDecel;
        /** Cap on the robot's acceleration along the path, in/s^2. */
        public double maxPathAccel;
        /** Cap on the robot's deceleration along the path, in/s^2 (positive number). */
        public double maxPathDecel;
        /** Cap on centripetal acceleration through curves, in/s^2. */
        public double maxCentripetalAccel;
        /** Cap on the robot's turning speed, rad/s. */
        public double maxAngVel;
        /** Sample spacing along the path, INCHES. */
        public double resolution;

        public Model copy() {
            Model m = new Model();
            m.trackWidthIn = trackWidthIn;
            m.lateralMultiplier = lateralMultiplier;
            m.kS = kS;
            m.kV = kV;
            m.kA = kA;
            m.voltage = voltage;
            m.driveVoltageFraction = driveVoltageFraction;
            m.brakeCurrentFraction = brakeCurrentFraction;
            m.maxWheelVel = maxWheelVel;
            m.maxWheelAccel = maxWheelAccel;
            m.maxWheelDecel = maxWheelDecel;
            m.maxPathAccel = maxPathAccel;
            m.maxPathDecel = maxPathDecel;
            m.maxCentripetalAccel = maxCentripetalAccel;
            m.maxAngVel = maxAngVel;
            m.resolution = resolution;
            return m;
        }

        /** Fastest steady wheel speed the voltage budget allows, in/s. */
        public double cruiseWheelVel() {
            return Math.min(maxWheelVel, Math.max(1.0, (voltage * driveVoltageFraction - kS) / kV));
        }
    }

    /**
     * Half-width of the window the wheel-acceleration-from-curving term (d wheel factor / ds) is
     * measured over, INCHES. Road Runner joins spline pieces with a step in the heading RATE (e.g.
     * splineToSplineHeading into splineToConstantHeading); a short difference turns that step into an
     * impossible wheel acceleration and the plan would crawl through every knot. The robot's inertia
     * filters such a step over an inch or two, so the term is measured over that distance.
     */
    public static double DERIVATIVE_WINDOW_IN = 1.5;

    private EnhancedProfile() {
    }

    /** {@code stock} re-timed with the motor-model profile (same path, never faster than stock). */
    public static TimeTrajectory retime(TimeTrajectory stock, Model m) {
        return new TimeTrajectory(stock.path, new TimeProfile(profile(stock.path, stock.profile.dispProfile, m)));
    }

    /**
     * A {@link PivotChainPath} timed as ONE motion (pivots and paths with no stop between them),
     * never above the speed caps of the paths it was built from.
     */
    public static TimeTrajectory retimeChain(PivotChainPath chain, Model m) {
        return new TimeTrajectory(chain, new TimeProfile(profile(chain, chain::velCap, m)));
    }

    /**
     * The motor-model displacement profile along {@code path}, starting and ending at rest, never
     * above {@code envelope}'s velocity (pass null for none).
     */
    public static DisplacementProfile profile(PosePath path, DisplacementProfile envelope, Model m) {
        return profile(path, envelope == null ? null : (DoubleUnaryOperator) s -> envelopeVel(envelope, s), m);
    }

    /** {@link #profile(PosePath, DisplacementProfile, Model)} with the speed cap as a function of displacement (null: none). */
    public static DisplacementProfile profile(PosePath path, DoubleUnaryOperator envelope, Model m) {
        double len = path.length();
        int n = Math.max(2, (int) Math.ceil(len / Math.max(0.05, m.resolution)));
        double ds = len / n;
        MecanumKinematics kin = new MecanumKinematics(m.trackWidthIn, m.lateralMultiplier);

        double[] s = new double[n + 1];
        double[][] j = new double[n + 1][];
        double[] vMax = new double[n + 1];
        double wheelCap = m.cruiseWheelVel();
        for (int i = 0; i <= n; i++) {
            s[i] = i * ds;
            Pose2dDual<Arclength> p = path.get(s[i], 3);
            j[i] = wheelFactors(kin, p);
            double jMax = 0;
            for (double w : j[i]) jMax = Math.max(jMax, Math.abs(w));
            double v = jMax < 1e-9 ? 1e9 : wheelCap / jMax;
            Vector2d curve = p.position.drop(2).value();
            double curvature = Math.hypot(curve.x, curve.y);
            if (curvature > 1e-6) v = Math.min(v, Math.sqrt(m.maxCentripetalAccel / curvature));
            double turnPerIn = Math.abs(p.heading.velocity().value());
            if (turnPerIn > 1e-9) v = Math.min(v, m.maxAngVel / turnPerIn);
            if (envelope != null) v = Math.min(v, Math.max(0.5, envelope.applyAsDouble(s[i])));
            vMax[i] = v;
        }
        double[][] dj = new double[n + 1][4];
        int window = Math.max(1, (int) Math.round(DERIVATIVE_WINDOW_IN / ds));
        for (int i = 0; i <= n; i++) {
            int a = Math.max(0, i - window), b = Math.min(n, i + window);
            for (int k = 0; k < 4; k++) dj[i][k] = (j[b][k] - j[a][k]) / (s[b] - s[a]);
        }

        for (int i = 0; i <= n; i++) vMax[i] = feasibleSpeed(j[i], dj[i], vMax[i], m);

        double[] v = new double[n + 1];
        v[0] = 0;
        for (int i = 0; i < n; i++) {
            double aUp = accelLimits(j[i], dj[i], v[i], m)[1];
            double next = Math.sqrt(Math.max(0, v[i] * v[i] + 2 * aUp * ds));
            v[i + 1] = Math.min(vMax[i + 1], next);
        }
        v[n] = 0;
        for (int i = n - 1; i >= 0; i--) {
            double aDown = accelLimits(j[i + 1], dj[i + 1], v[i + 1], m)[0];
            double prev = Math.sqrt(Math.max(0, v[i + 1] * v[i + 1] - 2 * aDown * ds));
            v[i] = Math.min(v[i], prev);
        }
        v[0] = 0;
        v[n] = 0;
        for (int i = 1; i < n; i++) v[i] = Math.max(v[i], 1e-3);

        List<Double> disps = new ArrayList<>(n + 1), vels = new ArrayList<>(n + 1), accels = new ArrayList<>(n);
        for (int i = 0; i <= n; i++) {
            disps.add(s[i]);
            vels.add(v[i]);
        }
        for (int i = 0; i < n; i++) accels.add((v[i + 1] * v[i + 1] - v[i] * v[i]) / (2 * ds));
        return new DisplacementProfile(disps, vels, accels);
    }

    /** Each wheel's speed per unit robot speed along the path (lf, lb, rb, rf). */
    static double[] wheelFactors(MecanumKinematics kin, Pose2dDual<Arclength> p) {
        Vector2d tangent = p.position.drop(1).value();
        Vector2d robot = p.heading.value().inverse().times(tangent);
        double turn = p.heading.velocity().value();
        MecanumKinematics.WheelVelocities<Time> w = kin.inverse(
                PoseVelocity2dDual.<Time>constant(new PoseVelocity2d(robot, turn), 1));
        return new double[]{w.leftFront.value(), w.leftBack.value(), w.rightBack.value(), w.rightFront.value()};
    }

    /**
     * {min, max} path acceleration at path speed {@code v} that keeps every wheel inside its voltage
     * and traction limits and the path caps. Wheel k: speed v*J, acceleration a*J + v^2*J'.
     */
    static double[] accelLimits(double[] jw, double[] djw, double v, Model m) {
        double[] r = rawAccelLimits(jw, djw, v, m);
        if (r[1] < r[0]) return new double[]{Math.min(r[0], 0), Math.max(r[1], 0)};
        return r;
    }

    /** Highest speed up to {@code cap} at which some path acceleration satisfies every wheel. */
    static double feasibleSpeed(double[] jw, double[] djw, double cap, Model m) {
        double[] r = rawAccelLimits(jw, djw, cap, m);
        if (r[1] >= r[0]) return cap;
        double lo = 0, hi = cap;
        for (int it = 0; it < 14; it++) {
            double mid = 0.5 * (lo + hi);
            double[] q = rawAccelLimits(jw, djw, mid, m);
            if (q[1] >= q[0]) lo = mid;
            else hi = mid;
        }
        return Math.max(lo, 0.5);
    }

    private static double[] rawAccelLimits(double[] jw, double[] djw, double v, Model m) {
        double lo = -m.maxPathDecel, hi = m.maxPathAccel;
        double drive = m.voltage * m.driveVoltageFraction, current = m.voltage * m.brakeCurrentFraction;
        for (int k = 0; k < 4; k++) {
            double J = jw[k];
            if (Math.abs(J) < 1e-6) continue;
            double wheelVel = v * J;
            double curveAccel = v * v * djw[k];
            double backEmf = m.kV * wheelVel;
            double base = m.kS * Math.signum(wheelVel) + backEmf + m.kA * curveAccel;
            double vMaxApplied = Math.min(drive, backEmf + current);
            double vMinApplied = Math.max(-drive, backEmf - current);
            double accHi = (vMaxApplied - base) / m.kA;
            double accLo = (vMinApplied - base) / m.kA;
            if (wheelVel >= 0) {
                accHi = Math.min(accHi, m.maxWheelAccel - curveAccel);
                accLo = Math.max(accLo, -m.maxWheelDecel - curveAccel);
            } else {
                accHi = Math.min(accHi, m.maxWheelDecel - curveAccel);
                accLo = Math.max(accLo, -m.maxWheelAccel - curveAccel);
            }
            double pathLo, pathHi;
            if (J > 0) {
                pathLo = accLo / J;
                pathHi = accHi / J;
            } else {
                pathLo = accHi / J;
                pathHi = accLo / J;
            }
            lo = Math.max(lo, pathLo);
            hi = Math.min(hi, pathHi);
        }
        return new double[]{lo, hi};
    }

    private static double envelopeVel(DisplacementProfile p, double s) {
        double v = p.get(Math.min(s, p.length)).get(1);
        return Math.max(v, 0.5);
    }

    /** Path displacement, speed and acceleration of {@code profile} at time {@code t}, as Road Runner duals. */
    public static DualNum<Time> at(TimeProfile profile, double t) {
        return profile.get(Math.max(0, Math.min(t, profile.duration)));
    }
}
