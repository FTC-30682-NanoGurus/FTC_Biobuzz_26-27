package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

import java.util.ArrayList;
import java.util.List;

/**
 * SHOOT ON THE MOVE (SOTM) for the turret: where to point the turret, and what distance to give
 * the velocity table, so a POLLEN launched while the robot drives and turns at any speed still lands
 * in the CELL.
 *
 * <h2>Why the shot misses while moving</h2>
 * A launched POLLEN keeps the velocity the shooter EXIT had at release (robot velocity plus the
 * tangential speed from the robot turning, omega x the exit's offset from robot centre). Over its
 * time of flight T it therefore drifts sideways by v*T from where it was aimed, and the range it
 * needs changes too (driving at the HIVE adds speed, driving away takes it off).
 *
 * <h2>Method: iterated VIRTUAL TARGET (what FRC 6328 / 5885 / 3256 and FTC teams such as
 * FutureForward and Solvers use)</h2>
 * Relative to the moving shooter the ball flies an ordinary stationary shot; the robot's velocity
 * then carries it along. So aim an ordinary stationary shot at the VIRTUAL target
 * G_v = G - v_exit * T, with T = TOF(distance to G_v). T depends on the distance, which depends on
 * T, so it is solved by fixed-point iteration (converges in 2-5 steps; it is a contraction while the
 * ball's own horizontal speed beats the robot's speed toward/away from the HIVE). The velocity
 * table is then read at the VIRTUAL distance, because that is the shot the ball actually flies
 * relative to the robot. Exact (no drag) for a fixed-hood flywheel whose speed comes from a
 * distance table - which is this robot.
 * <ol>
 *   <li>Velocity: odometry velocity (robot frame) -> field frame, low-pass filtered; acceleration
 *       from the filtered velocity, filtered harder.</li>
 *   <li>Latency: the pose is predicted LATENCY_S ahead (odometry age + loop + turret lag + the
 *       ball's time on the flywheel), constant-twist plus acceleration.</li>
 *   <li>Ball velocity at release = exit-point velocity = v + a*LATENCY_S + omega x r_exit.</li>
 *   <li>Fixed-point iteration on T (MAX_ITERATIONS, stop at TOF_TOLERANCE_S), drag-corrected drift
 *       (1 - e^(-kT)) / k when DRAG_K_PER_S > 0 (the TOF table already contains drag for still
 *       shots; k only fixes the extra drag from the robot's added speed - leave 0 until measured).</li>
 *   <li>Turret angle to G_v from the predicted pose; feedforward = bearing rate of G_v seen from the
 *       moving pivot minus the robot's turn rate.</li>
 *   <li>Shot gate: converged, contraction below MAX_CONTRACTION, lead within MAX_LEAD_IN, speed and
 *       acceleration within limits, virtual distance inside the velocity table, and the turret within
 *       a DISTANCE-SCALED tolerance: atan(ALLOWED_MISS_IN / virtual distance).</li>
 * </ol>
 *
 * <h2>TO MEASURE before it can be accurate</h2>
 * <ul>
 *   <li>TOF_TABLE: film still shots at 240 fps from 4-6 distances, count frames from the ball
 *       leaving the flywheel to entering the CELL, average several shots. THE most important number.</li>
 *   <li>LATENCY_S: strafe past the HIVE at a steady speed; shots that land consistently BEHIND the
 *       motion = raise it, AHEAD = lower it. Shots long/short when driving at/away from the HIVE =
 *       TOF table wrong.</li>
 *   <li>The velocity table (LaunchVelocityTable) must be tuned: SOTM range compensation runs through it.</li>
 *   <li>TurretConstants.TURRET_PIVOT_X/Y_IN and TURRET_EXIT_FORWARD_IN (omega x r term).</li>
 * </ul>
 */
@Config
public class ShootOnTheMove {

    /**
     * Time of flight, "exit distance INCHES : seconds" pairs, linearly interpolated, clamped at the
     * ends. TODO-MEASURE (placeholders from the CELL height: a ~38 in climb takes ~0.45 s).
     */
    public static String TOF_TABLE = "20:0.50, 40:0.56, 60:0.63, 80:0.70";
    /** Pose prediction horizon, SECONDS: odometry age + loop + turret lag + ball time on the wheel. TODO-TUNE. */
    public static double LATENCY_S = 0.05;
    /** Linear drag on the robot-added velocity, 1/SECOND. 0 = none (until measured). */
    public static double DRAG_K_PER_S = 0.0;
    public static int MAX_ITERATIONS = 10;
    public static double TOF_TOLERANCE_S = 0.0005;
    /** Above this the iteration is fragile (|dT_n / dT_n-1|), no shot. */
    public static double MAX_CONTRACTION = 0.8;

    /** Velocity low-pass time constant, SECONDS (odometry velocity is noisy). */
    public static double VELOCITY_FILTER_S = 0.04;
    /** Use acceleration to predict the pose and the release velocity. */
    public static boolean ACCEL_COMPENSATION = true;
    /** Acceleration low-pass time constant, SECONDS. */
    public static double ACCEL_FILTER_S = 0.10;

    /** No shot above this robot speed, IN/S. */
    public static double MAX_SPEED_IN_S = 80.0;
    /** No shot above this acceleration, IN/S^2 (the ball's release velocity is uncertain then). */
    public static double MAX_ACCEL_IN_S2 = 250.0;
    /** No shot when the virtual target is further than this from the real one, INCHES. */
    public static double MAX_LEAD_IN = 45.0;
    /** The virtual distance must be inside the velocity table's measured range (plus this margin, INCHES). */
    public static boolean REQUIRE_IN_TABLE = true;
    public static double TABLE_MARGIN_IN = 4.0;
    /** Sideways miss allowed at the CELL, INCHES: aim tolerance = atan(this / virtual distance). TODO-TUNE. */
    public static double ALLOWED_MISS_IN = 2.5;
    public static double MIN_TOLERANCE_DEG = 1.0;
    public static double MAX_TOLERANCE_DEG = 4.0;

    /** One solve. */
    public static final class Solution {
        public boolean valid;
        public String reason = "";
        /** Turret angle (not wrapped to the travel) and its feedforward, DEGREES, DEGREES/SECOND. */
        public double turretDeg, ffDegS;
        /** Virtual target, INCHES (field). */
        public double virtualX, virtualY;
        /** Exit distance to the virtual target (velocity table input) and to the real CELL, INCHES. */
        public double virtualDistanceIn, realDistanceIn;
        public double tofS, leadIn, contraction, toleranceDeg, speedInS, accelInS2;
        public int iterations;
        public Pose2d predicted;
    }

    // ---- filtered motion, FIELD frame ---------------------------------------------------------------
    private boolean haveVel = false;
    private long lastNs = 0L;
    private double vx, vy, w, ax, ay, prevVx, prevVy;

    public void reset() {
        haveVel = false;
        vx = vy = w = ax = ay = 0.0;
    }

    /** Call once per loop with the odometry pose and its ROBOT-frame velocity (in/s, rad/s CCW). */
    public void updateVelocity(long nowNs, Pose2d pose, PoseVelocity2d robotVel) {
        double h = pose.heading.toDouble(), c = Math.cos(h), s = Math.sin(h);
        double rx = 0, ry = 0, rw = 0;
        if (robotVel != null && robotVel.linearVel != null) {
            rx = robotVel.linearVel.x;
            ry = robotVel.linearVel.y;
            rw = robotVel.angVel;
        }
        double fx = c * rx - s * ry, fy = s * rx + c * ry;
        if (!haveVel) {
            vx = fx;
            vy = fy;
            w = rw;
            ax = ay = 0.0;
            prevVx = vx;
            prevVy = vy;
            lastNs = nowNs;
            haveVel = true;
            return;
        }
        double dt = (nowNs - lastNs) / 1e9;
        lastNs = nowNs;
        if (dt <= 1e-4 || dt > 0.25) return;
        double a = VELOCITY_FILTER_S <= 0 ? 1.0 : 1.0 - Math.exp(-dt / VELOCITY_FILTER_S);
        vx += a * (fx - vx);
        vy += a * (fy - vy);
        w += a * (rw - w);
        double b = ACCEL_FILTER_S <= 0 ? 1.0 : 1.0 - Math.exp(-dt / ACCEL_FILTER_S);
        ax += b * ((vx - prevVx) / dt - ax);
        ay += b * ((vy - prevVy) / dt - ay);
        prevVx = vx;
        prevVy = vy;
    }

    public double speedInS() {
        return Math.hypot(vx, vy);
    }

    public double fieldVx() { return vx; }
    public double fieldVy() { return vy; }
    public double yawRate() { return w; }

    /**
     * Solve for the CELL at (gx, gy) INCHES from the odometry pose.
     * @param currentTurretDeg the turret's angle now (only the exit point's offset uses it)
     * @param tableMinIn,tableMaxIn velocity table range, INCHES (NaN = not checked)
     */
    public Solution solve(Pose2d pose, double gx, double gy, double currentTurretDeg, double tableMinIn, double tableMaxIn) {
        Solution out = new Solution();
        double accel = Math.hypot(ax, ay);
        out.speedInS = speedInS();
        out.accelInS2 = accel;
        boolean useA = ACCEL_COMPENSATION;
        double axu = useA ? ax : 0.0, ayu = useA ? ay : 0.0;

        // 1. predicted pose at release
        double tl = Math.max(0.0, LATENCY_S);
        double h = pose.heading.toDouble();
        double hp = h + w * tl;
        double px = pose.position.x + vx * tl + 0.5 * axu * tl * tl;
        double py = pose.position.y + vy * tl + 0.5 * ayu * tl * tl;
        Pose2d pred = new Pose2d(px, py, hp);
        out.predicted = pred;

        // 2. release velocity of the shooter EXIT (field): v + a*tl + omega x r_exit
        double c = Math.cos(hp), s = Math.sin(hp);
        double rpx = c * TurretConstants.TURRET_PIVOT_X_IN - s * TurretConstants.TURRET_PIVOT_Y_IN;
        double rpy = s * TurretConstants.TURRET_PIVOT_X_IN + c * TurretConstants.TURRET_PIVOT_Y_IN;
        double shotDir = hp + Math.toRadians(TurretConstants.TURRET_MOUNT_OFFSET_DEG + currentTurretDeg);
        double rex = rpx + TurretConstants.TURRET_EXIT_FORWARD_IN * Math.cos(shotDir);
        double rey = rpy + TurretConstants.TURRET_EXIT_FORWARD_IN * Math.sin(shotDir);
        double lvx = vx + axu * tl, lvy = vy + ayu * tl;
        double bvx = lvx - w * rey, bvy = lvy + w * rex;        // ball's inherited velocity
        double pvx = lvx - w * rpy, pvy = lvy + w * rpx;        // pivot velocity (feedforward)

        // 3-4. fixed-point iteration on the time of flight
        double d0 = Turret.exitDistanceIn(pred, gx, gy);
        out.realDistanceIn = d0;
        double t = tof(d0), prevDt = Double.NaN, contraction = 0.0;
        boolean converged = false;
        int it = 0;
        double gvx = gx, gvy = gy, d = d0;
        int maxIt = Math.max(1, MAX_ITERATIONS);
        while (it < maxIt) {
            it++;
            double drift = alpha(t);
            gvx = gx - bvx * drift;
            gvy = gy - bvy * drift;
            d = Turret.exitDistanceIn(pred, gvx, gvy);
            double tn = tof(d), dT = tn - t;
            if (!Double.isNaN(prevDt) && Math.abs(prevDt) > 1e-9) contraction = Math.abs(dT / prevDt);
            prevDt = dT;
            t = tn;
            if (Math.abs(dT) < TOF_TOLERANCE_S) {
                converged = true;
                break;
            }
        }
        double drift = alpha(t);
        gvx = gx - bvx * drift;
        gvy = gy - bvy * drift;
        double lead = Math.hypot(gvx - gx, gvy - gy);
        boolean leadOk = lead <= MAX_LEAD_IN;
        if (!leadOk && lead > 1e-9) {   // keep the aim sane, never "firing backwards"
            gvx = gx + (gvx - gx) * MAX_LEAD_IN / lead;
            gvy = gy + (gvy - gy) * MAX_LEAD_IN / lead;
        }
        d = Turret.exitDistanceIn(pred, gvx, gvy);

        // 5. turret angle + feedforward
        out.turretDeg = Turret.aimAngleDeg(pred, gvx, gvy);
        out.ffDegS = Turret.aimRateDegS(pred, gvx, gvy, pvx, pvy, w);
        out.virtualX = gvx;
        out.virtualY = gvy;
        out.virtualDistanceIn = d;
        out.tofS = t;
        out.leadIn = lead;
        out.iterations = it;
        out.contraction = contraction;
        double tol = Math.toDegrees(Math.atan2(Math.max(0.0, ALLOWED_MISS_IN), Math.max(1.0, d)));
        out.toleranceDeg = Math.max(MIN_TOLERANCE_DEG, Math.min(MAX_TOLERANCE_DEG, tol));

        // 6. shot gate
        if (!converged) out.reason = "TOF did not converge";
        else if (contraction > MAX_CONTRACTION) out.reason = String.format("unstable (%.2f)", contraction);
        else if (!leadOk) out.reason = String.format("lead %.0f in > %.0f", lead, MAX_LEAD_IN);
        else if (out.speedInS > MAX_SPEED_IN_S) out.reason = String.format("too fast %.0f in/s", out.speedInS);
        else if (accel > MAX_ACCEL_IN_S2) out.reason = String.format("accelerating %.0f in/s^2", accel);
        else if (REQUIRE_IN_TABLE && !Double.isNaN(tableMinIn) && !Double.isNaN(tableMaxIn)
                && (d < tableMinIn - TABLE_MARGIN_IN || d > tableMaxIn + TABLE_MARGIN_IN)) {
            out.reason = String.format("virtual distance %.0f in outside the velocity table", d);
        }
        out.valid = out.reason.isEmpty();
        return out;
    }

    /** Sideways drift factor for a flight of t seconds: t, or (1 - e^-kt)/k with drag. */
    static double alpha(double t) {
        double k = DRAG_K_PER_S;
        return k > 1e-9 ? (1.0 - Math.exp(-k * t)) / k : t;
    }

    // ---- time of flight table -----------------------------------------------------------------------
    private static String parsedFrom = null;
    private static double[] tofD = new double[0], tofT = new double[0];

    /** Time of flight for an exit distance, SECONDS (interpolated, clamped at the ends). */
    public static double tof(double distanceIn) {
        parse();
        int n = tofD.length;
        if (n == 0) return 0.6;
        if (Double.isNaN(distanceIn) || distanceIn <= tofD[0]) return tofT[0];
        if (distanceIn >= tofD[n - 1]) return tofT[n - 1];
        for (int i = 1; i < n; i++) {
            if (distanceIn <= tofD[i]) {
                if (tofD[i] - tofD[i - 1] < 1e-9) return tofT[i];
                double f = (distanceIn - tofD[i - 1]) / (tofD[i] - tofD[i - 1]);
                return tofT[i - 1] + f * (tofT[i] - tofT[i - 1]);
            }
        }
        return tofT[n - 1];
    }

    private static synchronized void parse() {
        String src = TOF_TABLE;
        if (src == null) src = "";
        if (src.equals(parsedFrom)) return;
        List<double[]> rows = new ArrayList<>();
        for (String part : src.split("[,;]")) {
            String[] kv = part.trim().split(":");
            if (kv.length != 2) continue;
            try {
                double dd = Double.parseDouble(kv[0].trim()), tt = Double.parseDouble(kv[1].trim());
                if (tt > 0 && !Double.isNaN(dd)) rows.add(new double[]{dd, tt});
            } catch (NumberFormatException ignored) { }
        }
        rows.sort((a, b) -> Double.compare(a[0], b[0]));
        double[] d = new double[rows.size()], t = new double[rows.size()];
        for (int i = 0; i < rows.size(); i++) {
            d[i] = rows.get(i)[0];
            t[i] = rows.get(i)[1];
        }
        tofD = d;
        tofT = t;
        parsedFrom = src;
    }
}
