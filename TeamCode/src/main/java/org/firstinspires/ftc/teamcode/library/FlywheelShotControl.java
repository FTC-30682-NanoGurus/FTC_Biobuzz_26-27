package org.firstinspires.ftc.teamcode.library;

import com.acmerobotics.dashboard.config.Config;

/**
 * RAPID-FIRE CONSISTENCY for the flywheel: every on/off switch and number for the shot-control
 * features NGMotor.updateFlywheels runs when an opmode calls {@code NGMotor.setShotControl(true)}
 * (BiobuzzTurretTeleOp and the BIOBUZZ autos through Intake2_0, both switched by
 * BiobuzzTurretTeleOp.SHOT_CONTROL_ENABLED; other teleops still run the old kLoad/kRamp law untouched).
 * All live-tunable on FTC Dashboard under "FlywheelShotControl".
 *
 * WHY THE OLD LAW OVERSHOOTS: the load term kLoad + kRamp * seconds is OPEN LOOP - it only knows how
 * long the transfer has been running, not whether a ball is actually in the wheel. With kLoad 0.95
 * on top of kF * 920 ~ 0.41 the motor is pinned at full power for the whole volley, so whenever the
 * gap before the next ball is a little longer (or after the last ball, while RT is still held) the
 * wheel accelerates straight past target. The first ball, on the other hand, meets a wheel that is
 * sitting at its steady-state droop (kI = 0) anywhere inside the 50 tps at-speed band.
 *
 * THE FIXES, in the order they matter (each can be switched off on its own):
 *   1. LOAD_VELOCITY_GATE - the load boost only acts while the wheel is BELOW target and fades out
 *      over LOAD_TAPER_TPS as it gets back, so it can never push the wheel past target. It is now
 *      "closed loop on the dip" instead of "open loop on time", which is what makes uneven gaps
 *      between balls stop mattering.
 *   2. LOAD_PREDICTIVE_CUTOFF - the fade uses where the wheel WILL be LOOKAHEAD_S from now
 *      (velocity + acceleration * lookahead), so the boost is already off when it arrives at target
 *      instead of being cut late and coasting over (filter + hub + motor lag).
 *   3. OVERSHOOT_BRAKE - above target by more than OVERSHOOT_BRAKE_DEADBAND_TPS, a much stronger kP
 *      pulls the power below the hold level (the motor then brakes on its back-EMF) so any overshoot
 *      dies within a few loops instead of coasting down on friction.
 *   4. HOLD_INTEGRAL - removes the steady-state droop the first ball sees: a slow integral that only
 *      learns while the wheel is idling at speed (frozen during each ball dip and for HOLD_I_HOLDOFF_S after
 *      a ball), so it cannot wind up during the volley and cause overshoot afterwards.
 *   5. STRICT_READY (teleop) - the gate only opens / first ball only feeds once the FILTERED speed has
 *   5. STRICT_READY (teleop) - the gate only opens / first ball only feeds once the FILTERED speed has
 *      been within READY_TOLERANCE_TPS of target for READY_SETTLE_MS, not "anywhere within 50 tps".
 *   6. FEED_METERING (teleop, default OFF) - pauses the transfer while the wheel is still deep in a
 *      dip so the NEXT ball cannot arrive before it has recovered. The only fix for two balls
 *      arriving almost together (no controller can add energy faster than full power); costs a little
 *      throughput, which is why it is off by default.
 */
@Config
public class FlywheelShotControl {

    // ---- 1. velocity-gated load boost ----------------------------------------------------------
    public static boolean LOAD_VELOCITY_GATE = true;
    /** Boost is fully off when the (predicted) wheel is within this of target, tps. */
    public static double LOAD_CUTOFF_TPS = 15.0;
    /** ...and ramps from 0 to full over this much more deficit, tps (full boost at cutoff + taper). */
    public static double LOAD_TAPER_TPS = 10;
    /**
     * kRamp's timer only counts while the boost is actually acting (wheel below target), so a long
     * gap between balls does not leave a huge ramp waiting for the next ball. false = seconds since
     * the transfer started, as before.
     */
    public static boolean RAMP_ONLY_WHILE_BOOSTING = true;

    // ---- 2. predictive cutoff -------------------------------------------------------------------
    public static boolean LOAD_PREDICTIVE_CUTOFF = true;
    /** How far ahead to predict the wheel speed for the cutoff, SECONDS (raise if it still overshoots). */
    public static double LOOKAHEAD_S = 0.06; //0.026 / 0.035
    /** EMA weight for the acceleration estimate (0..1, higher = faster but noisier). */
    public static double ACCEL_ALPHA = 0.45;

    // ---- 3. overshoot brake ---------------------------------------------------------------------
    public static boolean OVERSHOOT_BRAKE = true;
    /** Overshoot (velocity above target) before the brake kP takes over, tps. */
    public static double OVERSHOOT_BRAKE_DEADBAND_TPS = 25.0;
    /** kP used above target past the deadband (power per tps). ~5x kpStable. */
    public static double KP_OVERSHOOT = 0.0035;
    /** Lowest total power the brake may command. 0 = coast/regen brake only; negative = active reverse (careful). */
    public static double OVERSHOOT_MIN_POWER = 0.0;

    // ---- 4. hold integral (steady-state droop) -------------------------------------------------
    public static boolean HOLD_INTEGRAL = true;
    /** Power per (tps * second). */
    public static double HOLD_KI = 0.0006;
    /** Only integrates while |error| is below this, tps. */
    public static double HOLD_I_BAND_TPS = 20.0;
    /** Frozen this long after a dip (|error| >= HOLD_I_BAND_TPS), SECONDS. Must exceed the gap between balls. */
    public static double HOLD_I_HOLDOFF_S = 0.25;
    /** Integral contribution clamp, +- power. */
    public static double HOLD_I_MAX_POWER = 0.08;

    // ---- 5. strict ready gate (BiobuzzTurretTeleOp) ---------------------------------------------
    public static boolean STRICT_READY = true;
    public static double READY_TOLERANCE_TPS = 15.0;
    public static double READY_SETTLE_MS = 60.0;
    /**
     * Safety: if the strict band is never met (e.g. HOLD_INTEGRAL off and the wheel droops more than
     * READY_TOLERANCE_TPS), fall back to the normal 50 tps at-speed check after this long, ms.
     */
    public static double READY_FALLBACK_MS = 400.0;

    // ---- 6. feed metering (BiobuzzTurretTeleOp) --------------------------------------------------
    public static boolean FEED_METERING = false;
    /** Pause the transfer while the filtered wheel speed is more than this below target, tps. */
    public static double FEED_PAUSE_DROP_TPS = 60.0;
    /** ...and resume once it is back within this, tps. */
    public static double FEED_RESUME_TPS = 30.0;
    /** Transfer power while paused (0 = stop; a little keeps balls pressed against each other). */
    public static double FEED_PAUSE_POWER = 0.15;
    /** Never pause longer than this, SECONDS (safety: a stuck ball cannot hang the volley). */
    public static double FEED_PAUSE_MAX_S = 0.4;

    // ---- ball detection (telemetry / graphs only) ------------------------------------------------
    /** A raw drop of at least this below target, starting from within READY band, counts one ball, tps. */
    public static double BALL_DETECT_DROP_TPS = 30.0;

    private FlywheelShotControl() { }
}
