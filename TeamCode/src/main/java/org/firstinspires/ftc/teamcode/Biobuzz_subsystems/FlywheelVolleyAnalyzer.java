package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Watches the flywheel through one volley (right trigger held, 4 POLLEN in a row) and says what to
 * do with kP RECOVERY: raise it, lower it, or leave it, with the exact number to type in.
 *
 * Plain Java (no FTC classes) so it can be unit tested off the robot. The teleop calls
 * {@link #begin} when the trigger goes down, {@link #sample} every loop, {@link #end} on release,
 * then prints {@link #report()} until the next volley.
 *
 * HOW IT READS A VOLLEY. Every ball that goes through the wheel steals speed: a DIP. For each dip it
 * records how deep it went (raw and as the controller saw it through its ALPHA filter), how long
 * the wheel took to come back within {@link #RECOVERED_TPS} of target, how far it overshot after,
 * whether the next ball arrived before it was back, and how often the commanded power was pinned
 * at full (no kP can do better than full power). The commanded power is rebuilt from the same
 * formula NGMotor.updateFlywheels uses, so no extra hub reads are needed.
 *
 * THE DECISION, in this order:
 *   1. filtered droop never got past RecoveryThreshold -> kP recovery never ran; the threshold is
 *      the knob, not kP.
 *   2. overshoot past the at-speed tolerance -> LOWER (the next ball would leave too fast).
 *   3. power pinned at full for most of the recovery -> kP is past the point where it helps;
 *      LOWER to the value that just reaches full power at the bottom of the dip (same speed back,
 *      less overshoot). If it is still slow, that is the motor/gearing/battery, not kP.
 *   4. slow (not back before the next ball, or slower than the target time) and little overshoot
 *      -> RAISE in proportion to how slow, capped per step and near the full-power value.
 *   5. otherwise KEEP.
 */
public class FlywheelVolleyAnalyzer {

    // ---- tunables (the teleop exposes its own copies on the dashboard if wanted) ----------------
    /** Raw error (target - velocity) that counts as a ball hitting the wheel, tps. */
    public static double DIP_START_TPS = 60.0;
    /** Back within this of target = recovered, tps. Tighter than the gate's at-speed tolerance. */
    public static double RECOVERED_TPS = 25.0;
    /** Recovery time goal, ms. 0 = 80% of the measured time between balls (300 ms with one ball). */
    public static double TARGET_RECOVERY_MS = 0.0;
    /** After recovery, watch this long for overshoot, s. */
    public static double OVERSHOOT_WINDOW_S = 0.4;
    /** Largest change one recommendation makes (x1.5 up, x0.6 down) so tuning converges, not swings. */
    public static double MAX_STEP_UP = 1.5, MAX_STEP_DOWN = 0.6;
    /** Commanded power at or above this counts as pinned at full. */
    public static double SATURATED_POWER = 0.98;

    // ---- gains for this volley -------------------------------------------------------------------
    private double kpRecovery, kpStable, kF, threshold, tolerance, voltage, kLoad, kRamp;

    // ---- state -----------------------------------------------------------------------------------
    private enum State { WAITING_FOR_FEED, IDLE, IN_DIP, POST }
    private State state = State.WAITING_FOR_FEED;
    private boolean active = false;
    private double feedStartT = Double.NaN;
    private double prevRawVel = Double.NaN, lastTarget = 0.0;
    private final double[] preErr = new double[30];
    private int preCount = 0;

    /** One ball. */
    public static class Dip {
        public double tStart, tPeak = Double.NaN, tRecovered = Double.NaN;
        public double speedBefore;          // raw wheel speed the sample before the dip, tps
        public double peakErr, peakFilteredErr, minErrAfterPeak = Double.MAX_VALUE;
        public double overshoot = 0.0;      // max (velocity - target) after recovery, tps
        public int loops, saturatedLoops, recoveryModeLoops;
        public boolean recovered() { return !Double.isNaN(tRecovered); }
        public double recoveryMs() { return recovered() ? (tRecovered - tStart) * 1000.0 : Double.NaN; }
    }

    private final List<Dip> dips = new ArrayList<>();
    private Dip cur;

    // ---- result ----------------------------------------------------------------------------------
    private final List<String> report = new ArrayList<>();
    private double recommendedKp = Double.NaN, recommendedThreshold = Double.NaN;
    private String verdict = "";

    public void begin(double kpRecovery, double kpStable, double kF, double recoveryThreshold,
                      double atSpeedTolerance, double batteryVoltage, double kLoad, double kRamp) {
        this.kpRecovery = kpRecovery;
        this.kpStable = kpStable;
        this.kF = kF;
        this.threshold = recoveryThreshold;
        this.tolerance = atSpeedTolerance;
        this.voltage = batteryVoltage > 1.0 ? batteryVoltage : 12.0;
        this.kLoad = kLoad;
        this.kRamp = kRamp;
        dips.clear();
        cur = null;
        state = State.WAITING_FOR_FEED;
        feedStartT = Double.NaN;
        prevRawVel = Double.NaN;
        preCount = 0;
        active = true;
        report.clear();
        report.add("recording volley...");
    }

    public boolean isActive() { return active; }

    /**
     * One control loop. smoothVel is NGMotor's ALPHA-filtered velocity (what its P term acts on);
     * feeding is whether the transfer is pushing balls into the wheel this loop.
     */
    public void sample(double tSec, double target, double rawVel, double smoothVel, boolean feeding) {
        sample(tSec, target, rawVel, smoothVel, feeding, Double.NaN);
    }

    /**
     * Same, with the power NGMotor actually commanded this loop (NGMotor.getLastPower). Pass it when
     * NGMotor's shot control is on - its gated boost / brake / hold integral are not in the formula
     * this class rebuilds. NaN = rebuild it from the gains as before.
     */
    public void sample(double tSec, double target, double rawVel, double smoothVel, boolean feeding,
                       double commandedPower) {
        if (!active) return;
        lastTarget = target;
        double e = target - rawVel;
        double fe = target - smoothVel;

        // the same power NGMotor.updateFlywheels commands (kI = kD = 0 for the POLLEN wheel)
        if (feeding && Double.isNaN(feedStartT)) feedStartT = tSec;
        double load = feeding ? kLoad + kRamp * (tSec - feedStartT) : 0.0;
        double p = fe > threshold ? fe * kpRecovery : fe * kpStable;
        double power = !Double.isNaN(commandedPower) ? commandedPower
                : Math.max(-1.0, Math.min(1.0, (p + kF * target + load) * (12.0 / voltage)));

        switch (state) {
            case WAITING_FOR_FEED:
                if (feeding) state = State.IDLE;
                else { pushPre(e); break; }
                // fall through: a ball can already be in the wheel on the first feeding loop
            case IDLE:
                if (dips.isEmpty() && cur == null) pushPre(e);
                if (e > DIP_START_TPS) startDip(tSec, e, fe);
                break;
            case IN_DIP:
                cur.loops++;
                if (power >= SATURATED_POWER) cur.saturatedLoops++;
                if (fe > threshold) cur.recoveryModeLoops++;
                if (cur.minErrAfterPeak <= cur.peakErr - 0.5 * DIP_START_TPS
                        && e > cur.minErrAfterPeak + DIP_START_TPS) {
                    // the wheel was coming back and got hit again: next ball before recovery
                    dips.add(cur);
                    cur = null;
                    startDip(tSec, e, fe);
                    break;
                }
                if (fe > cur.peakFilteredErr) cur.peakFilteredErr = fe;
                if (e > cur.peakErr) {
                    cur.peakErr = e;
                    cur.tPeak = tSec;
                    cur.minErrAfterPeak = e;
                } else if (e < cur.minErrAfterPeak) {
                    cur.minErrAfterPeak = e;
                }
                if (e < RECOVERED_TPS) {
                    cur.tRecovered = tSec;
                    state = State.POST;
                }
                break;
            case POST:
                cur.overshoot = Math.max(cur.overshoot, -e);
                if (e > DIP_START_TPS) {
                    dips.add(cur);
                    cur = null;
                    startDip(tSec, e, fe);
                } else if (tSec - cur.tRecovered > OVERSHOOT_WINDOW_S) {
                    dips.add(cur);
                    cur = null;
                    state = State.IDLE;
                }
                break;
        }
        prevRawVel = rawVel;
    }

    private void pushPre(double e) {
        preErr[preCount % preErr.length] = e;
        preCount++;
    }

    private void startDip(double t, double e, double fe) {
        cur = new Dip();
        cur.tStart = t;
        cur.tPeak = t;
        cur.peakErr = e;
        cur.peakFilteredErr = fe;
        cur.minErrAfterPeak = e;
        cur.speedBefore = Double.isNaN(prevRawVel) ? lastTarget - e : prevRawVel;
        state = State.IN_DIP;
    }

    /** Trigger released: close the volley and work out the recommendation. */
    public void end() {
        if (!active) return;
        active = false;
        if (cur != null) dips.add(cur);
        cur = null;
        analyze();
    }

    public List<String> report() { return report; }
    public List<Dip> dips() { return dips; }
    /** NaN = no change recommended. */
    public double recommendedKp() { return recommendedKp; }
    /** NaN = no change recommended. */
    public double recommendedThreshold() { return recommendedThreshold; }
    public String verdict() { return verdict; }

    // =============================================================================================

    private void analyze() {
        report.clear();
        recommendedKp = Double.NaN;
        recommendedThreshold = Double.NaN;
        if (dips.isEmpty()) {
            verdict = "NO DATA";
            report.add(state == State.WAITING_FOR_FEED
                    ? "no balls fed (transfer never ran) - nothing to analyze"
                    : String.format("no dips over %.0f tps - the wheel barely noticed the balls; nothing to tune", DIP_START_TPS));
            return;
        }

        int n = dips.size();
        double[] peak = new double[n], fpeak = new double[n], over = new double[n], before = new double[n];
        List<Double> recMs = new ArrayList<>();
        int unrecovered = 0, sat = 0, recLoops = 0;
        for (int i = 0; i < n; i++) {
            Dip d = dips.get(i);
            peak[i] = d.peakErr;
            fpeak[i] = d.peakFilteredErr;
            over[i] = d.overshoot;
            before[i] = d.speedBefore;
            if (d.recovered()) recMs.add(d.recoveryMs()); else unrecovered++;
            sat += d.saturatedLoops;
            recLoops += d.recoveryModeLoops;
        }
        double medPeak = median(peak), medFPeak = median(fpeak), medOver = median(over);
        double maxOver = max(over);
        double medRec = recMs.isEmpty() ? Double.NaN : median(toArray(recMs));
        double interval = Double.NaN;
        if (n >= 2) {
            double[] gaps = new double[n - 1];
            for (int i = 1; i < n; i++) gaps[i - 1] = (dips.get(i).tStart - dips.get(i - 1).tStart) * 1000.0;
            interval = median(gaps);
        }
        double goalMs = TARGET_RECOVERY_MS > 0 ? TARGET_RECOVERY_MS : !Double.isNaN(interval) ? 0.8 * interval : 300.0;
        double satFrac = recLoops > 0 ? (double) sat / recLoops : 0.0;
        // P that takes the commanded power exactly to full at the bottom of the median dip
        double pAvail = voltage / 12.0 - kF * lastTarget - kLoad;
        double kpSat = medFPeak > 0 && pAvail > 0 ? pAvail / medFPeak : Double.NaN;

        // ---- per-ball lines --------------------------------------------------------------------
        report.add(String.format("%d ball%s, target %.0f tps, battery %.1f V, kP rec %s", n, n == 1 ? "" : "s",
                lastTarget, voltage, fmt(kpRecovery)));
        double pre = preMean();
        if (!Double.isNaN(pre)) report.add(String.format("before 1st ball: %+.0f tps from target%s", -pre,
                Math.abs(pre) > RECOVERED_TPS ? "  (steady error = kF / kP stable, not kP recovery)" : ""));
        for (int i = 0; i < n; i++) {
            Dip d = dips.get(i);
            report.add(String.format("#%d  left at %.0f  drop %.0f (ctrl saw %.0f)  %s  over %+.0f  full pwr %d%%",
                    i + 1, d.speedBefore, d.peakErr, d.peakFilteredErr,
                    d.recovered() ? String.format("back in %.0f ms", d.recoveryMs()) : "NOT BACK before next ball",
                    d.overshoot, d.recoveryModeLoops > 0 ? Math.round(100.0 * d.saturatedLoops / d.recoveryModeLoops) : 0));
        }
        report.add(String.format("shot-to-shot speed spread %.0f tps (consistency)  median gap %s  goal %.0f ms",
                max(before) - min(before), Double.isNaN(interval) ? "-" : String.format("%.0f ms", interval), goalMs));
        report.add(String.format("full-power kP (just maxes power at the dip bottom) = %s", fmt(kpSat)));

        // ---- decision ----------------------------------------------------------------------------
        boolean slow = unrecovered > 0 || (!Double.isNaN(medRec) && medRec > goalMs);
        double next = kpRecovery;
        String why;
        if (!Double.isNaN(pre) && Math.abs(pre) > tolerance) {
            verdict = "FIX kF FIRST";
            why = String.format("the wheel sat %.0f tps %s target BEFORE any ball - that is kF (pollenKF) or the "
                    + "battery, not kP recovery. Fix that, then re-run.", Math.abs(pre), pre > 0 ? "below" : "above");
        } else if (medFPeak <= threshold) {
            verdict = "KEEP kP - LOWER THRESHOLD";
            recommendedThreshold = Math.max(20.0, roundTo(0.5 * medFPeak, 5.0));
            why = String.format("filtered drop %.0f never passed RecoveryThreshold %.0f, so kP recovery never ran. "
                    + "Set pollenRecoveryThreshold = %.0f first, then shoot again.", medFPeak, threshold, recommendedThreshold);
        } else if (medOver > tolerance || maxOver > 1.5 * tolerance) {
            verdict = "LOWER";
            double f = clamp(tolerance / Math.max(medOver, maxOver / 1.5), MAX_STEP_DOWN, 0.9);
            next = kpRecovery * f;
            if (satFrac > 0.5 && !Double.isNaN(kpSat)) next = Math.min(next, Math.max(kpSat, kpRecovery * MAX_STEP_DOWN));
            why = String.format("overshoot %.0f tps (max %.0f) is past the %.0f tolerance - the next ball would leave fast.",
                    medOver, maxOver, tolerance);
        } else if (satFrac >= 0.5) {
            if (!Double.isNaN(kpSat) && kpSat < 0.9 * kpRecovery) {
                verdict = "LOWER";
                next = Math.max(kpSat, kpRecovery * MAX_STEP_DOWN);
                why = String.format("power pinned at full %.0f%% of the recovery: the extra kP does nothing but risk overshoot.",
                        100 * satFrac);
            } else {
                verdict = "KEEP";
                why = String.format("power already at full %.0f%% of the recovery - more kP cannot recover faster.", 100 * satFrac);
            }
            if (slow) why += " Still slow = motor/gearing/battery limit: raise flywheelKLoad or slow the transfer.";
        } else if (slow && medOver < 0.5 * tolerance && !Double.isNaN(kpSat) && kpRecovery >= 1.25 * kpSat) {
            verdict = "KEEP";
            why = String.format("slow, but kP is already %.1fx the full-power value - more kP only adds overshoot. "
                    + "Slowness is the motor/gearing/battery or the feed rate: raise flywheelKLoad or slow the transfer.",
                    kpRecovery / kpSat);
        } else if (slow && medOver < 0.5 * tolerance) {
            verdict = "RAISE";
            double ratio = unrecovered > 0 || Double.isNaN(medRec) ? MAX_STEP_UP : medRec / goalMs;
            next = kpRecovery * clamp(ratio, 1.1, MAX_STEP_UP);
            if (!Double.isNaN(kpSat)) next = Math.min(next, 1.25 * kpSat);
            why = unrecovered > 0
                    ? String.format("%d of %d balls hit before the wheel was back - it is too soft.", unrecovered, n)
                    : String.format("back in %.0f ms vs %.0f ms goal, little overshoot - room to push harder.", medRec, goalMs);
        } else if (slow) {
            verdict = "KEEP";
            why = String.format("slow (%s) but overshoot %.0f is already half the tolerance - raising would overshoot. "
                    + "Try a slower transfer or more flywheelKLoad.", unrecovered > 0 ? unrecovered + " not back" : String.format("%.0f ms", medRec), medOver);
        } else {
            verdict = "KEEP";
            why = String.format("back in %.0f ms (goal %.0f), overshoot %.0f - this is a good kP recovery.", medRec, goalMs, medOver);
        }
        if (verdict.equals("LOWER") || verdict.equals("RAISE")) {
            recommendedKp = round3(next);
            report.add(0, String.format("%s: set pollenKpRecovery = %s  (was %s, x%.2f)", verdict, fmt(recommendedKp),
                    fmt(kpRecovery), recommendedKp / kpRecovery));
        } else {
            report.add(0, verdict + ": pollenKpRecovery " + fmt(kpRecovery) + (Double.isNaN(recommendedThreshold) ? "" :
                    String.format(", pollenRecoveryThreshold %.0f", recommendedThreshold)));
        }
        report.add(1, "why: " + why);
        if (n < 3) report.add(2, "only " + n + " ball(s) seen - shoot a full 4 before trusting this");
    }

    private double preMean() {
        int k = Math.min(preCount, preErr.length);
        if (k < 5) return Double.NaN;
        double s = 0;
        for (int i = 0; i < k; i++) s += preErr[i];
        return s / k;
    }

    // ---- small helpers ---------------------------------------------------------------------------
    static double median(double[] a) {
        double[] b = a.clone();
        Arrays.sort(b);
        int m = b.length / 2;
        return b.length % 2 == 1 ? b[m] : 0.5 * (b[m - 1] + b[m]);
    }
    static double max(double[] a) { double m = -Double.MAX_VALUE; for (double v : a) m = Math.max(m, v); return m; }
    static double min(double[] a) { double m = Double.MAX_VALUE; for (double v : a) m = Math.min(m, v); return m; }
    static double[] toArray(List<Double> l) { double[] a = new double[l.size()]; for (int i = 0; i < a.length; i++) a[i] = l.get(i); return a; }
    static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
    static double roundTo(double v, double step) { return Math.round(v / step) * step; }
    /** Three significant figures: 0.0013542 -> 0.00135. */
    static double round3(double v) {
        if (v == 0 || Double.isNaN(v)) return v;
        double scale = Math.pow(10, 2 - Math.floor(Math.log10(Math.abs(v))));
        return Math.round(v * scale) / scale;
    }
    static String fmt(double v) { return Double.isNaN(v) ? "-" : String.format("%.3g", v); }
}
