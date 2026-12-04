package org.firstinspires.ftc.teamcode.library;

import com.acmerobotics.dashboard.config.Config;

/**
 * SPIN-UP MODE for a flywheel: full power from rest (or any big drop) until the wheel is about to
 * reach target, then the normal PIDF takes over. Works with both NGMotor control laws, but only on a
 * motor that asked for it with {@code NGMotor.setSpinUpMode(true)}: BiobuzzTurretTeleOp and every BIOBUZZ
 * auto (Intake2_0), both switched by BiobuzzTurretTeleOp.SPIN_UP_MODE. Live-tunable on FTC Dashboard
 * under "FlywheelSpinUp".
 *
 * WHY: kpRecovery only gives full power while the wheel is more than RecoveryThreshold (80 tps) below
 * target. In the last 80 tps only kpStable * error is added on top of the kF hold power (0.0011 * 80
 * = 0.09 at most, shrinking as it closes), so a heavy wheel crawls the last stretch for seconds.
 * A flywheel stops accelerating as soon as the power drops back to the hold level, so full power
 * almost all the way is safe: the only overshoot comes from the velocity reading's lag, which the
 * lookahead covers.
 *
 * TUNING (graph velocity vs target from rest):
 *   - Overshoots above target after spin-up: raise LOOKAHEAD_S by 0.02 or EXIT_BELOW_TPS by 5.
 *   - Hits full power, then still crawls the last few tps: lower EXIT_BELOW_TPS by 5 (not below 0).
 */
@Config
public class FlywheelSpinUp {
    /** Master switch (the per-motor setSpinUpMode must also be on). */
    public static boolean ENABLED = true;
    /** Spin-up starts when the wheel is more than this below target and nothing is being fed, tps. */
    public static double ENTER_BELOW_TPS = 80.0;
    /** ...and ends once the PREDICTED speed is within this of target, tps. */
    public static double EXIT_BELOW_TPS = 5.0;
    /** How far ahead the speed is predicted (velocity + acceleration * this): covers the reading's lag, SECONDS. */
    public static double LOOKAHEAD_S = 0.0; //0.03
    /** Smoothing of the acceleration estimate, 0..1 (1 = raw, no smoothing). */
    public static double ACCEL_ALPHA = 0.15; //0.15

    private FlywheelSpinUp() { }
}
