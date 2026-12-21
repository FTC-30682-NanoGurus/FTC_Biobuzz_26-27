package org.firstinspires.ftc.teamcode.opmodes.testing_opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.Turret;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.TurretConstants;
import org.firstinspires.ftc.teamcode.library.BulkRead;

/**
 * Bench opmode for the MOTOR turret. Put the robot on the floor (or a box), turret facing straight
 * FORWARD before INIT - the encoder is zeroed at INIT. Graph "angle", "target" and "power" on FTC
 * Dashboard while tuning.
 *
 * <h2>0. Start position</h2>
 * The turret must face STRAIGHT FORWARD at INIT: the encoder is zeroed there (BACK re-zeroes).
 *
 * <h2>1. Encoder (by hand, in INIT) then motor (left stick, after START)</h2>
 * In INIT the motor coasts: turn the turret by hand to the robot's LEFT exactly 90 degrees - the angle
 * must read ~+90. Negative = flip TurretConstants.TURRET_ENCODER_REVERSED; wrong size =
 * the encoder ratio wrong (TURRET_THROUGH_BORE_* with the Through Bore, else TURRET_GEAR_RATIO /
 * TURRET_MOTOR_TICKS_PER_REV), or the encoder cable is on another port.
 * After START push the left stick LEFT gently: the turret must turn LEFT. If it turns right, flip
 * TurretConstants.TURRET_MOTOR_REVERSED (motor only; the two flags are independent) and restart.
 * If the encoder and motor disagree the turret runs away from every target; the runaway guard
 * (TURRET_RUNAWAY_GUARD) then stops it and says so - BACK clears it.
 *
 * <h2>2. Friction (kS)</h2>
 * Hold RIGHT TRIGGER: the power ramps up slowly from 0 until the turret starts moving; the power at
 * that moment is printed as "kS found". Put a little less than that in TURRET_KS.
 *
 * <h2>3. Position steps - START SLOW, then speed up ONE number at a time</h2>
 * A = 0, dpad right/left = +/-STEP_DEG from the current target, B / X = the left / right limit
 * minus 5 degrees, Y = sweep back and forth between +/-SWEEP_DEG (tracking test). Graph "angle",
 * "target", "power" on Dashboard. TurretConstants starts on SAFE values (max 90 deg/s, power cap
 * 0.35, KVEL 0). Ladder - after each change do several dpad steps; if it overshoots or chatters,
 * go back to the last good value and move on:
 * <ol>
 *   <li>TURRET_POS_KP 3 -> 4 -> 6 -> 8: stop just before it overshoots.</li>
 *   <li>TURRET_KVEL 0 -> 0.0005 -> 0.001 -> 0.0015: tighter tracking (Y sweep); chatter = too high.</li>
 *   <li>TURRET_MAX_POWER 0.35 -> 0.5 -> 0.7 -> 1.0.</li>
 *   <li>TURRET_MAX_VEL_DEG_S 90 -> 150 -> 250 -> 400 together with TURRET_DECEL_DEG_S2 300 -> 600 -> 1000
 *       -> 1500 (STEP_DEG up to 45-90, SWEEP_RATE_DEG_S up to 120-200 as you go).</li>
 *   <li>Re-check POS_KP / KVEL at full speed; TURRET_DEADBAND_DEG back down toward 0.4 if it holds still.</li>
 * </ol>
 *
 * <h2>4. Travel limit</h2>
 * TurretConstants.TURRET_LIMIT_DEG is the travel each way for EVERY opmode. Check B / X stop short
 * of the hard stops and cables. BACK re-zeroes (turret must face forward).
 */
@Config
@TeleOp(name = "Turret Tuning", group = "turret")
public class TurretTuningOpMode extends LinearOpMode {

    public static double STEP_DEG = 15.0; //45 - start small
    public static double SWEEP_DEG = 150.0;   // stays inside the +-TURRET_LIMIT_DEG travel (180)
    /** Sweep speed for the tracking test, DEGREES/SECOND. */
    public static double SWEEP_RATE_DEG_S = 30.0; //120 - start slow
    /** Open-loop power at full left stick. */
    public static double MANUAL_POWER = 0.30; //0.15 - start slow
    /** kS search: power ramp, per second. */
    public static double KS_RAMP_PER_S = 0.08;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        BulkRead bulkRead = new BulkRead(hardwareMap);
        bulkRead.setManual();
        Turret turret = new Turret(hardwareMap, telemetry, true);

        // INIT: motor coasts and is never powered, so the turret can be turned BY HAND to check the encoder.
        turret.setFloat(true);
        boolean prevBackInit = false;
        while (!isStarted() && !isStopRequested()) {
            bulkRead.clearCache();
            if (gamepad1.back && !prevBackInit) turret.rezero();
            prevBackInit = gamepad1.back;
            turret.refresh();
            telemetry.addLine("TURRET TUNING - INIT (motor OFF, turn the turret by hand)");
            telemetry.addLine("1. Face the turret straight FORWARD, press BACK = zero here (INIT already zeroed it).");
            telemetry.addLine("2. Turn it by hand to the robot's LEFT exactly 90 deg: angle must read about +90.");
            telemetry.addLine("   NEGATIVE -> flip TurretConstants.TURRET_ENCODER_REVERSED (live).");
            telemetry.addLine("   Wrong SIZE (e.g. 40 or 200) -> encoder ratio / ticks wrong, or encoder cable on another port.");
            telemetry.addData("Encoder", TurretConstants.TURRET_USE_THROUGH_BORE
                    ? "REV Through Bore on the idler (TURRET_THROUGH_BORE_*)" : "turret MOTOR encoder (TURRET_MOTOR_TICKS_PER_REV / TURRET_GEAR_RATIO)");
            telemetry.addLine("3. Turn it back to FORWARD, press BACK, then START.");
            telemetry.addData("angle", "%.1f deg", turret.getAngleDeg());
            telemetry.addData("raw ticks", turret.getRawTicks());
            telemetry.addData("Ticks per degree", "%.3f", Turret.ticksPerDeg());
            telemetry.addData("Travel", "+-%.0f deg (TurretConstants.TURRET_LIMIT_DEG)", Turret.maxAngleDeg());
            telemetry.update();
        }
        turret.setFloat(false);
        if (isStopRequested()) return;

        double target = 0.0, ksPower = 0.0, ksFound = Double.NaN;
        boolean sweeping = false, prevA = false, prevB = false, prevX = false, prevY = false;
        boolean prevL = false, prevR = false, prevBack = false;
        double sweepPhase = 0.0, sweepDir = 1.0;
        ElapsedTime loop = new ElapsedTime(), stepTimer = new ElapsedTime();
        double settleS = Double.NaN, peakOver = 0.0, stepFrom = 0.0;
        boolean settled = true;

        while (opModeIsActive()) {
            bulkRead.clearCache();
            double dt = Math.min(0.1, loop.seconds());
            loop.reset();

            double oldTarget = target;
            if (gamepad1.a && !prevA) { target = 0.0; sweeping = false; }
            if (gamepad1.b && !prevB) { target = Turret.maxAngleDeg() - 5.0; sweeping = false; }
            if (gamepad1.x && !prevX) { target = Turret.minAngleDeg() + 5.0; sweeping = false; }
            if (gamepad1.dpad_right && !prevR) { target = Turret.clampAngle(target + STEP_DEG); sweeping = false; }
            if (gamepad1.dpad_left && !prevL) { target = Turret.clampAngle(target - STEP_DEG); sweeping = false; }
            if (gamepad1.y && !prevY) { sweeping = !sweeping; sweepPhase = turret.getAngleDeg(); }
            if (gamepad1.back && !prevBack) { turret.rezero(); target = 0.0; sweeping = false; }
            prevA = gamepad1.a; prevB = gamepad1.b; prevX = gamepad1.x; prevY = gamepad1.y;
            prevL = gamepad1.dpad_left; prevR = gamepad1.dpad_right; prevBack = gamepad1.back;
            if (target != oldTarget) {
                stepTimer.reset();
                stepFrom = turret.getAngleDeg();
                settled = false;
                peakOver = 0.0;
                settleS = Double.NaN;
            }

            String mode;
            if (Math.abs(gamepad1.left_stick_x) > 0.05) {
                turret.setManualPower(-gamepad1.left_stick_x * MANUAL_POWER);
                target = turret.getAngleDeg();
                sweeping = false;
                mode = "MANUAL (left stick)";
            } else if (gamepad1.right_trigger > 0.5) {
                ksPower += KS_RAMP_PER_S * dt;
                turret.setManualPower(ksPower);
                if (Double.isNaN(ksFound) && Math.abs(turret.getVelocityDegS()) > 5.0) ksFound = ksPower;
                target = turret.getAngleDeg();
                mode = "kS SEARCH (right trigger)";
            } else {
                ksPower = 0.0;
                double ff = 0.0;
                if (sweeping) {
                    sweepPhase += sweepDir * SWEEP_RATE_DEG_S * dt;
                    if (sweepPhase > SWEEP_DEG) { sweepPhase = SWEEP_DEG; sweepDir = -1.0; }
                    if (sweepPhase < -SWEEP_DEG) { sweepPhase = -SWEEP_DEG; sweepDir = 1.0; }
                    target = sweepPhase;
                    ff = sweepDir * SWEEP_RATE_DEG_S;
                }
                turret.setTarget(target, ff);
                mode = sweeping ? "SWEEP (Y)" : "HOLD TARGET";
            }
            if (gamepad1.right_trigger <= 0.5) ksPower = 0.0;
            turret.update();

            if (!settled && !sweeping) {
                double dir = Math.signum(target - stepFrom);
                peakOver = Math.max(peakOver, dir * (turret.getAngleDeg() - target));
                if (turret.onTarget()) {
                    settled = true;
                    settleS = stepTimer.seconds();
                }
            }

            telemetry.addData("Mode", mode);
            telemetry.addData("angle", "%.2f", turret.getAngleDeg());
            telemetry.addData("target", "%.2f", turret.getTargetDeg());
            telemetry.addData("velocity (deg/s)", "%.1f", turret.getVelocityDegS());
            telemetry.addData("power", "%.3f", turret.getLastPower());
            telemetry.addData("error", "%.2f", turret.getTargetDeg() - turret.getAngleDeg());
            telemetry.addData("Last step", Double.isNaN(settleS) ? "settling..." : String.format("settled in %.2f s, overshoot %.1f deg", settleS, peakOver));
            telemetry.addData("kS found", Double.isNaN(ksFound) ? "hold RT" : String.format("%.3f (set TURRET_KS a bit below)", ksFound));
            telemetry.addData("Travel", "+-%.0f deg   at limit: %s", Turret.maxAngleDeg(), turret.isAtHardStop());
            turret.telemetry();
            telemetry.addLine("FIRST: push the left stick LEFT gently - the turret must turn LEFT and the angle go UP."
                    + " Turns RIGHT -> flip TurretConstants.TURRET_MOTOR_REVERSED (restart the opmode).");
            telemetry.addLine("A=0  dpad L/R=step  B/X=limits  Y=sweep  LS=manual  RT=kS  BACK=rezero (+ clears a runaway stop)");
            telemetry.update();
        }
        turret.stop();
    }
}
