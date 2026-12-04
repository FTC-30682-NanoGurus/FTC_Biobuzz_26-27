package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * TRANSFER JAM GUARD (BiobuzzTurretTeleOp TRANSFER_JAM_GUARD_ENABLED): while the transfer runs at
 * INTAKE speed (TRANSFER_INTAKE_POWER, carrying pollen up to the closed gate - never while shooting,
 * reversing or unjamming), a current that stays at or above JAM_CURRENT_AMPS for JAM_CONFIRM_MS means
 * it is jammed, and {@link #update} returns true once (the teleop then switches the transfer off and
 * latches it off until the driver presses A, B or RT).
 *
 * The motor's start-up inrush is ignored for INRUSH_IGNORE_MS every time it starts. getCurrent() is not
 * in the bulk read (one extra hub round trip, ~1-2 ms), so it is only read while the guard is watching.
 *
 * TUNE JAM_CURRENT_AMPS on the robot: watch "Transfer current" while intaking normally (pollen moving
 * up, and resting against the closed gate), then while the transfer is jammed, and set it between
 * the two, closer to the jammed reading.
 */
@Config
public class TransferJamGuard {
    /** Current that means "transfer jammed", AMPS. PLACEHOLDER - tune on the robot. */
    public static double JAM_CURRENT_AMPS = 4.0;
    /** Ignore the start-up inrush for this long after the transfer starts at intake speed, MILLISECONDS. */
    public static double INRUSH_IGNORE_MS = 250.0;
    /** The current must stay over the threshold this long (a pollen squeezing past is shorter), MILLISECONDS. */
    public static double JAM_CONFIRM_MS = 150.0;

    private final DcMotorEx motor;
    private final ElapsedTime runTimer = new ElapsedTime(), aboveTimer = new ElapsedTime();
    private boolean wasRunning = false, above = false;
    private double amps = Double.NaN, tripAmps = Double.NaN;

    public TransferJamGuard(DcMotorEx transferMotor) {
        motor = transferMotor;
    }

    /**
     * Once per loop.
     * @param watching the transfer is running at intake speed this loop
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
            if (aboveTimer.milliseconds() >= JAM_CONFIRM_MS) {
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
}
