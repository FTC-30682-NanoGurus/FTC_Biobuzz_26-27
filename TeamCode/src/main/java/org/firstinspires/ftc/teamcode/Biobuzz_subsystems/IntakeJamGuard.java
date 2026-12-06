package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * INTAKE JAM GUARD - BiobuzzTurretTeleOp (INTAKE_JAM_GUARD_ENABLED); not used by the autos for now.
 * While the intake ROLLERS run in at intake speed (never while shooting
 * or reversing), a roller current at or above JAM_CURRENT_AMPS for JAM_TIME_S means the intake is
 * jammed (robot full, rollers stalled), and {@link #update} returns true once.
 *
 * Separate from TransferJamGuard, which watches the TRANSFER motor.
 *
 * The motor's start-up inrush is ignored for INRUSH_IGNORE_MS each time it starts. getCurrent() is not
 * in the bulk read (one extra hub round trip, ~1-2 ms), so it is only read while the guard is watching.
 *
 * TUNE JAM_CURRENT_AMPS on the robot: watch "Intake jam" telemetry while intaking normally, then with
 * the rollers stalled against a full robot, and set it between the two, closer to the stalled reading.
 */
@Config
public class IntakeJamGuard {
    /** Roller current that means "intake jammed", AMPS. PLACEHOLDER - tune on the robot. */
    public static double JAM_CURRENT_AMPS = 2.8;
    /** The current must stay over the threshold this long, SECONDS. */
    public static double JAM_TIME_S = 0.60;
    /** Ignore the start-up inrush for this long after the rollers start, MILLISECONDS. */
    public static double INRUSH_IGNORE_MS = 250.0;

    private final DcMotorEx motor;
    private final ElapsedTime runTimer = new ElapsedTime(), aboveTimer = new ElapsedTime();
    private boolean wasRunning = false, above = false;
    private double amps = Double.NaN, tripAmps = Double.NaN;

    public IntakeJamGuard(DcMotorEx rollerMotor) {
        motor = rollerMotor;
    }

    /**
     * Once per loop.
     * @param watching the rollers are running in at intake speed this loop
     * @return true on the loop a jam is confirmed
     */
    public boolean update(boolean watching) {
        if (!watching || motor == null) {
            wasRunning = false;
            above = false;
            return false;
        }
        if (!wasRunning) {
            wasRunning = true;
            runTimer.reset();
            above = false;
        }
        amps = motor.getCurrent(CurrentUnit.AMPS);
        if (runTimer.milliseconds() < INRUSH_IGNORE_MS) return false;
        if (amps >= JAM_CURRENT_AMPS) {
            if (!above) {
                above = true;
                aboveTimer.reset();
            }
            if (aboveTimer.seconds() >= JAM_TIME_S) {
                tripAmps = amps;
                wasRunning = false;
                above = false;
                return true;
            }
        } else {
            above = false;
        }
        return false;
    }

    public void reset() {
        wasRunning = false;
        above = false;
    }

    /** Last reading, AMPS (NaN until watched once). */
    public double getAmps() {
        return amps;
    }

    public double getTripAmps() {
        return tripAmps;
    }

    /** How long the current has been over the threshold right now, SECONDS (0 if not). */
    public double getAboveS() {
        return above ? aboveTimer.seconds() : 0.0;
    }
}
