package com.example.meepmeeptesting;

// Copy of TeamCode roadrunner/PivotChainPath.java (pivot + path chains, full-speed pivots that roll into the path) so
// MeepMeep shows the enhanced auto with its real timing. Keep in sync: only this package line and comment differ.

import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.Curves;
import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.Rotation2dDual;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.Vector2dDual;
import com.acmerobotics.roadrunner.VelConstraint;

import java.lang.Math;
import java.util.ArrayList;
import java.util.List;

/**
 * Turn-in-place pivots and Road Runner paths chained into ONE path, so the motor-model profile
 * ({@link EnhancedProfile}) times the whole thing as a single continuous motion: a full-speed pivot,
 * then straight off down the path with no stop between them.
 *
 * <p>The chain is parametrised by a pseudo-length u. On a pivot, u advances {@code radius} inches per
 * radian; with the radius equal to the kinematic track width, one unit of u asks the turning wheels
 * for the same speed as one inch of straight driving, so the profile's per-wheel voltage / traction /
 * turn-rate limits apply to pivots exactly as they do to paths.
 *
 * <p>Where a pivot meets a path, the two are joined by a ROLL-OUT (pivot into path) or ROLL-IN (path
 * into pivot), like a tank pivot rolling into a straight: over a short stretch of u the turn rate
 * fades linearly to zero while the speed along the path rises linearly from zero. The wheels on the
 * outside of the turn keep a constant speed and the inside wheels reverse smoothly, so no wheel ever
 * sees a speed step and the profile never has to slow down for the join. The pivot runs at full rate
 * almost to the end; only its last {@code blend} radians are finished while the robot rolls the first
 * {@code radius * blend} inches of the path (half of an in-place pivot of the same angle would take).
 *
 * <p>Pure Road Runner core: runs offline and in MeepMeep (a copy lives in MeepMeepTesting - keep them
 * in sync).
 */
public final class PivotChainPath implements PosePath {

    private static final class Piece {
        final boolean pivot;
        final double start;
        double length;
        final Vector2d at;
        final double fromRad, deltaRad;
        final PosePath path;
        final VelConstraint cap;
        final double pathLen;
        /** Signed blend angles at the path's start (pivot before it) and end (pivot after it), RADIANS. */
        double bIn, bOut;
        /** Pseudo-length of each blend (2 * radius * |b|) and the path arclength it covers (radius * |b|). */
        double lIn, lOut, sIn, sOut;

        Piece(double start, Vector2d at, double fromRad, double deltaRad, double radius) {
            this.pivot = true;
            this.start = start;
            this.length = Math.abs(deltaRad) * radius;
            this.at = at;
            this.fromRad = fromRad;
            this.deltaRad = deltaRad;
            this.path = null;
            this.cap = null;
            this.pathLen = 0;
        }

        Piece(double start, PosePath path, VelConstraint cap, double bIn, double bOut, double radius) {
            this.pivot = false;
            this.start = start;
            this.at = null;
            this.fromRad = 0;
            this.deltaRad = 0;
            this.path = path;
            this.cap = cap;
            this.pathLen = path.length();
            this.bIn = bIn;
            this.bOut = bOut;
            this.sIn = radius * Math.abs(bIn);
            this.sOut = radius * Math.abs(bOut);
            this.lIn = 2 * sIn;
            this.lOut = 2 * sOut;
            this.length = pathLen - sIn - sOut + lIn + lOut;
        }

        /** Path arclength s and its first two derivatives with respect to the local pseudo-length x. */
        double[] arc(double x) {
            if (lIn > 1e-9 && x < lIn) return new double[]{x * x / (2 * lIn), x / lIn, 1 / lIn};
            double y = length - x;
            if (lOut > 1e-9 && y < lOut) return new double[]{pathLen - y * y / (2 * lOut), y / lOut, -1 / lOut};
            return new double[]{sIn + (x - lIn), 1, 0};
        }

        /** Heading offset from the path's own heading and its first two derivatives in x. */
        double[] offset(double x) {
            double d0 = 0, d1 = 0, d2 = 0;
            if (lIn > 1e-9 && x < lIn) {
                double f = 1 - x / lIn;
                d0 += -bIn * f * f;
                d1 += 2 * bIn * f / lIn;
                d2 += -2 * bIn / (lIn * lIn);
            }
            double y = length - x;
            if (lOut > 1e-9 && y < lOut) {
                double f = 1 - y / lOut;
                d0 += bOut * f * f;
                d1 += 2 * bOut * f / lOut;
                d2 += 2 * bOut / (lOut * lOut);
            }
            return new double[]{d0, d1, d2};
        }
    }

    private final List<Piece> pieces = new ArrayList<>();
    private final double length;

    private PivotChainPath(List<Piece> pieces) {
        this.pieces.addAll(pieces);
        Piece last = pieces.get(pieces.size() - 1);
        this.length = last.start + last.length;
    }

    /** Builds a chain from a start pose: paths in order, pivots implied wherever the heading changes. */
    public static final class Builder {
        private final Pose2d startPose;
        private final double radius, blendRad, blendIn;
        private final List<PosePath> paths = new ArrayList<>();
        private final List<VelConstraint> caps = new ArrayList<>();
        private final List<Double> blends = new ArrayList<>();
        private double endRad = Double.NaN;

        /**
         * @param radius   pivot pseudo-radius, INCHES (use the kinematic track width)
         * @param blendRad at most this much of each pivot is finished while rolling on the adjacent path, RADIANS
         * @param blendIn  ...and at most this many inches of that path are rolled while it finishes, INCHES
         */
        public Builder(Pose2d startPose, double radius, double blendRad, double blendIn) {
            this.startPose = startPose;
            this.radius = Math.max(1e-3, radius);
            this.blendRad = Math.max(0, blendRad);
            this.blendIn = Math.max(0, blendIn);
        }

        /** Appends a path (it must start where the chain is). {@code cap} limits the speed on it (null: none). */
        public Builder then(PosePath path, VelConstraint cap) {
            return then(path, cap, Double.NaN);
        }

        /**
         * As {@link #then(PosePath, VelConstraint)}, with at most {@code maxBlendIn} INCHES of this path
         * rolled while an adjacent pivot finishes, at either end (NaN: the chain's). 0 keeps both
         * adjacent pivots fully in place, e.g. while backing out of a FLOWER with the ramp still down.
         */
        public Builder then(PosePath path, VelConstraint cap, double maxBlendIn) {
            paths.add(path);
            caps.add(cap);
            blends.add(maxBlendIn);
            return this;
        }

        /** Ends the chain with a pivot to {@code headingRad}. */
        public Builder endHeading(double headingRad) {
            endRad = headingRad;
            return this;
        }

        private double blendInchesFor(int i) {
            double own = blends.get(i).isNaN() ? blendIn : Math.max(0, Math.min(blendIn, blends.get(i)));
            return Math.min(own, 0.4 * paths.get(i).length());
        }

        public PivotChainPath build() {
            if (paths.isEmpty() && Double.isNaN(endRad)) throw new IllegalArgumentException("empty pivot chain");
            int n = paths.size();
            double[] deltas = new double[n + 1];
            double heading = startPose.heading.toDouble();
            Vector2d at = startPose.position;
            for (int i = 0; i < n; i++) {
                PosePath p = paths.get(i);
                if (p.begin(1).position.value().minus(at).norm() > 0.5) {
                    throw new IllegalArgumentException("pivot chain path " + i + " does not start where the chain is");
                }
                deltas[i] = wrap(p.begin(1).heading.value().toDouble() - heading);
                at = p.end(1).position.value();
                heading = p.end(1).heading.value().toDouble();
            }
            deltas[n] = Double.isNaN(endRad) ? 0 : wrap(endRad - heading);

            double[] bIn = new double[n], bOut = new double[n];
            for (int k = 0; k <= n; k++) {
                double room = Math.abs(deltas[k]);
                if (room < 1e-9) continue;
                double out = k == 0 ? 0 : Math.min(blendRad, blendInchesFor(k - 1) / radius);
                double in = k == n ? 0 : Math.min(blendRad, blendInchesFor(k) / radius);
                if (out > 0 && in > 0) {
                    out = Math.min(out, room / 2);
                    in = Math.min(in, room / 2);
                } else {
                    out = Math.min(out, room);
                    in = Math.min(in, room);
                }
                double sgn = Math.signum(deltas[k]);
                if (k > 0) bOut[k - 1] = sgn * out;
                if (k < n) bIn[k] = sgn * in;
            }

            List<Piece> out = new ArrayList<>();
            double u = 0;
            heading = startPose.heading.toDouble();
            at = startPose.position;
            for (int k = 0; k <= n; k++) {
                double before = k == 0 ? 0 : bOut[k - 1];
                double after = k == n ? 0 : bIn[k];
                double inPlace = deltas[k] - before - after;
                if (Math.abs(inPlace) > 1e-6) {
                    Piece pv = new Piece(u, at, heading + before, inPlace, radius);
                    out.add(pv);
                    u += pv.length;
                }
                if (k == n) break;
                PosePath p = paths.get(k);
                Piece pp = new Piece(u, p, caps.get(k), bIn[k], bOut[k], radius);
                out.add(pp);
                u += pp.length;
                at = p.end(1).position.value();
                heading = p.end(1).heading.value().toDouble();
            }
            if (out.isEmpty()) throw new IllegalArgumentException("pivot chain does not move");
            return new PivotChainPath(out);
        }
    }

    @Override
    public double length() {
        return length;
    }

    @Override
    public Pose2dDual<Arclength> begin(int n) {
        return get(0, n);
    }

    @Override
    public Pose2dDual<Arclength> end(int n) {
        return get(length, n);
    }

    @Override
    public Pose2dDual<Arclength> get(double u, int n) {
        Piece p = pieceAt(u);
        double local = Math.max(0, Math.min(p.length, u - p.start));
        if (p.pivot) {
            double rate = p.length < 1e-9 ? 0 : p.deltaRad / p.length;
            return new Pose2dDual<>(Vector2dDual.<Arclength>constant(p.at, n),
                    Rotation2dDual.exp(dual(n, p.fromRad + rate * local, rate, 0)));
        }
        double[] a = p.arc(local);
        Pose2dDual<Arclength> q = p.path.get(Math.max(0, Math.min(p.pathLen, a[0])), 3);
        double s1 = a[1], s2 = a[2];
        Vector2d pos = q.position.value();
        Vector2d d1 = q.position.drop(1).value();
        Vector2d d2 = q.position.drop(2).value();
        Vector2d v1 = d1.times(s1);
        Vector2d v2 = d2.times(s1 * s1).plus(d1.times(s2));
        double th = q.heading.value().toDouble();
        double w1 = q.heading.velocity().get(0), w2 = q.heading.velocity().get(1);
        double[] o = p.offset(local);
        DualNum<Arclength> x = dual(n, pos.x, v1.x, v2.x);
        DualNum<Arclength> y = dual(n, pos.y, v1.y, v2.y);
        DualNum<Arclength> h = dual(n, th + o[0], w1 * s1 + o[1], w2 * s1 * s1 + w1 * s2 + o[2]);
        return new Pose2dDual<>(new Vector2dDual<>(x, y), Rotation2dDual.exp(h));
    }

    /** Speed cap along u under {@code u}: its path builder's robot-speed constraint over ds/du, or +infinity. */
    public double velCap(double u) {
        Piece p = pieceAt(u);
        if (p.pivot || p.cap == null) return Double.POSITIVE_INFINITY;
        double local = Math.max(0, Math.min(p.length, u - p.start));
        double[] a = p.arc(local);
        double s = Math.max(0, Math.min(p.pathLen, a[0]));
        double robot = p.cap.maxRobotVel(p.path.get(s, 2), p.path, s);
        return a[1] < 1e-3 ? Double.POSITIVE_INFINITY : robot / a[1];
    }

    /**
     * Progress along the chain for a measured pose, near {@code guess}: by heading while pivoting,
     * by position projection on a path (blended with heading inside a roll-out / roll-in). Never goes
     * backwards past the piece {@code guess} is in.
     */
    public double project(Pose2d pose, double guess) {
        int i = indexAt(guess);
        double u = guess;
        for (int step = 0; step < 4 && i < pieces.size(); step++) {
            Piece p = pieces.get(i);
            double local;
            if (p.pivot) {
                double done = wrap(pose.heading.toDouble() - p.fromRad);
                double frac = Math.abs(p.deltaRad) < 1e-9 ? 1 : done / p.deltaRad;
                if (frac < -0.5) frac += 2 * Math.PI / Math.abs(p.deltaRad);
                frac = Math.max(0, Math.min(1, frac));
                local = frac * p.length;
            } else {
                double sGuess = p.arc(Math.max(0, Math.min(p.length, u - p.start)))[0];
                double s = Math.max(0, Math.min(p.pathLen, Curves.project(p.path, pose.position, sGuess)));
                local = localFor(p, s, pose.heading.toDouble());
            }
            u = p.start + local;
            boolean atEnd = local >= p.length - (p.pivot ? 0.02 * p.length + 1e-6 : 0.05);
            if (!atEnd || i == pieces.size() - 1) break;
            i++;
            u = pieces.get(i).start;
        }
        return Math.max(0, Math.min(length, u));
    }

    /** Local pseudo-length for path arclength {@code s}, using the heading where position barely moves. */
    private static double localFor(Piece p, double s, double headingRad) {
        if (p.lIn > 1e-9 && s < p.sIn) {
            double xPos = Math.sqrt(2 * p.lIn * Math.max(0, s));
            double off = wrap(headingRad - p.path.get(s, 1).heading.value().toDouble());
            double ratio = Math.max(0, Math.min(1, off / -p.bIn));
            double xHead = p.lIn * (1 - Math.sqrt(ratio));
            double w = xPos / p.lIn;
            return w * xPos + (1 - w) * xHead;
        }
        if (p.lOut > 1e-9 && s > p.pathLen - p.sOut) {
            double yPos = Math.sqrt(2 * p.lOut * Math.max(0, p.pathLen - s));
            double off = wrap(headingRad - p.path.get(s, 1).heading.value().toDouble());
            double ratio = Math.max(0, Math.min(1, off / p.bOut));
            double yHead = p.lOut * (1 - Math.sqrt(ratio));
            double w = yPos / p.lOut;
            return p.length - (w * yPos + (1 - w) * yHead);
        }
        return p.lIn + (s - p.sIn);
    }

    /** Positions where the chain turns in place, for planning checks. */
    public int pivotCount() {
        int c = 0;
        for (Piece p : pieces) if (p.pivot) c++;
        return c;
    }

    private Piece pieceAt(double u) {
        return pieces.get(indexAt(u));
    }

    private int indexAt(double u) {
        for (int i = 0; i < pieces.size(); i++) {
            Piece p = pieces.get(i);
            if (u < p.start + p.length || i == pieces.size() - 1) return i;
        }
        return pieces.size() - 1;
    }

    private static DualNum<Arclength> dual(int n, double v0, double v1, double v2) {
        double[] a = new double[n];
        double[] src = {v0, v1, v2};
        for (int i = 0; i < n; i++) a[i] = i < 3 ? src[i] : 0;
        return new DualNum<>(a);
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
