package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The POLLEN turret: one DC motor ({@link TurretConstants#TURRET_MOTOR_NAME}, an AndyMark NeverRest
 * 19.2:1 through a 64T -> 220T stage, 3.4375:1), its built-in encoder, and a position controller. It also
 * holds the aim GEOMETRY (where the turret has to point to hit a field point), so the teleop and
 * the autos aim with exactly the same maths.
 *
 * <h2>Angles</h2>
 * DEGREES, CCW-positive (turret turned to the robot's LEFT is +), 0 = the turret's zero, which is
 * {@link TurretConstants#TURRET_MOUNT_OFFSET_DEG} from robot forward (0 = straight forward).
 * Travel is +-{@link TurretConstants#TURRET_LIMIT_DEG}: that ONE constant is the travel limit for
 * every opmode (teleop, every auto, the tuning opmode), read live, so changing it on Dashboard
 * changes them all. 180 = a full 360 turn, cable limited (no slip ring): {@link #track} handles the
 * back of the robot, where the turret has to swing round the long way.
 *
 * <h2>Zero</h2>
 * The motor encoder only counts relative to where it was reset, so the turret must face its zero
 * (straight forward) when it is reset:
 * <ul>
 *   <li>Every AUTO resets it at INIT ({@code rezero = true}) - line the turret up forward first.</li>
 *   <li>TeleOp KEEPS the zero only if the last opmode that zeroed it was an AUTO (the hub keeps
 *       counting between opmodes); after the tuning opmode or anything else, or with no auto since the
 *       Robot Controller app started, it resets at INIT - line it up forward first.</li>
 * </ul>
 *
 * <h2>Control</h2>
 * Position -> velocity -> power, all in degrees: the position error asks for a velocity (capped by
 * {@link TurretConstants#TURRET_MAX_VEL_DEG_S}, and by what can still brake at
 * {@link TurretConstants#TURRET_DECEL_DEG_S2}), plus the caller's feedforward rate (how fast the
 * target is moving in the robot frame, e.g. while the chassis turns), and the power is
 * kS + kV * velocity + kVel * velocity error. Never pushes further out past a travel limit.
 */
public class Turret {

    /** An opmode reset the encoder since the Robot Controller app started (see "Zero" above). */
    private static boolean zeroedThisSession = false;
    /** That zero was set by an AUTO (Intake2_0 marks it) - the only zero the teleop keeps. */
    private static boolean zeroFromAuto = false;

    private final Telemetry telemetry;
    private DcMotorEx motor;
    /** The motor port the angle is read from: the turret motor itself, or the Through Bore's port. */
    private DcMotorEx encoder;
    /** true = the encoder is another port's input: never reset it, keep the zero in software. */
    private boolean separateEncoderPort = false;
    /** Software zero for a separate encoder port, RAW ticks (static: an auto's zero carries into the teleop). */
    private static int encoderZeroTicks = 0;
    /** Overflow-corrected velocity (the hub reports velocity as 16 bits; the Through Bore exceeds that). */
    private int lastPosTicks = 0;
    private long lastPosNs = 0;
    private String hardwareFault = "";

    private double targetDeg = 0.0;
    private double ffDegS = 0.0;
    private boolean lastCommandClamped = false;
    private double angleDeg = 0.0, velocityDegS = 0.0;
    /**
     * The latest turret reading, for the CAMERA ON THE TURRET (HiveAligner / HiveWatcher read it to
     * know where the camera points at each frame, with no wiring in the opmodes). Static: one turret.
     */
    private static volatile double publishedAngleDeg = 0.0, publishedRateDegS = 0.0;
    private static volatile long publishedNs = 0;
    private double lastPower = Double.NaN;
    private boolean manual = false;
    private double manualPower = 0.0;
    private boolean keptZero = false;
    private int rawTicks = 0;
    private boolean runawayTripped = false, runawayWatching = false;
    private double runawayStartErr = 0.0, runawayMinAwaySpeed = 0.0, runawayErrSign = 0.0, runawayLastTarget = 0.0;
    /** Settle hysteresis state (see update). */
    private boolean settled = false;

    /**
     * @param rezero true = reset the encoder here (the turret must be facing its zero). false = keep
     *               the zero an AUTO set earlier this session (see markAutoZero), else reset here.
     */
    public Turret(HardwareMap hardwareMap, Telemetry telemetry, boolean rezero) {
        this.telemetry = telemetry;
        try {
            motor = hardwareMap.get(DcMotorEx.class, TurretConstants.TURRET_MOTOR_NAME);
            motor.setDirection(TurretConstants.TURRET_MOTOR_REVERSED
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            encoder = motor;
            String port = TurretConstants.TURRET_THROUGH_BORE_PORT_NAME;
            if (TurretConstants.TURRET_USE_THROUGH_BORE && port != null && !port.trim().isEmpty()
                    && !port.trim().equals(TurretConstants.TURRET_MOTOR_NAME)) {
                encoder = hardwareMap.get(DcMotorEx.class, port.trim());
                separateEncoderPort = true;
            }
            if (rezero || !zeroedThisSession || !zeroFromAuto) {
                resetEncoderHere();
                zeroedThisSession = true;
                zeroFromAuto = false;
            } else {
                keptZero = true;
            }
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setPower(0.0);
            lastPower = 0.0;
        } catch (Exception e) {
            motor = null;
            encoder = null;
            hardwareFault = "turret motor '" + TurretConstants.TURRET_MOTOR_NAME + "' or encoder port '"
                    + TurretConstants.TURRET_THROUGH_BORE_PORT_NAME + "' not found: " + e.getMessage();
            if (telemetry != null) telemetry.addLine("TURRET: " + hardwareFault);
        }
    }

    /**
     * Marks the zero just set as an AUTO's (Intake2_0 calls this). The teleop keeps only such a zero;
     * after any other opmode (tuning, tests) it zeroes again at INIT.
     */
    public static void markAutoZero() {
        zeroFromAuto = zeroedThisSession;
    }

    /** Old constructor shape: keeps an auto's zero, else zeroes here (teleop behaviour). */
    public Turret(HardwareMap hardwareMap, Telemetry telemetry) {
        this(hardwareMap, telemetry, false);
    }

    // =============================================================================================
    // Limits and units - all derived live from TurretConstants
    // =============================================================================================

    /** Encoder ticks per turret DEGREE: Through Bore (8192 x 220/33 / 360) or motor (537.6 x 220/64 / 360). */
    public static double ticksPerDeg() {
        if (TurretConstants.TURRET_USE_THROUGH_BORE) {
            return TurretConstants.TURRET_THROUGH_BORE_TICKS_PER_REV * TurretConstants.TURRET_THROUGH_BORE_GEAR_RATIO / 360.0;
        }
        return TurretConstants.TURRET_MOTOR_TICKS_PER_REV * TurretConstants.TURRET_GEAR_RATIO / 360.0;
    }

    /** Zero the angle here: hardware reset on the turret motor's own port, software zero on another port. */
    private void resetEncoderHere() {
        if (separateEncoderPort) {
            encoderZeroTicks = encoder.getCurrentPosition();
        } else {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        lastPosNs = 0;
    }

    public static double maxAngleDeg() {
        return Math.abs(TurretConstants.TURRET_LIMIT_DEG);
    }

    public static double minAngleDeg() {
        return -Math.abs(TurretConstants.TURRET_LIMIT_DEG);
    }

    /** Clamps an angle to the travel limits, DEGREES. */
    public static double clampAngle(double deg) {
        return Math.max(minAngleDeg(), Math.min(maxAngleDeg(), deg));
    }

    /**
     * Turret angle at time t (nanoTime), DEGREES, extrapolated from the latest reading; 0 (facing
     * forward) if no turret has been read in the last 0.5 s (no turret in this opmode).
     */
    public static double publishedAngleDeg(long t) {
        long ns = publishedNs;
        if (ns == 0 || Math.abs(t - ns) > 500_000_000L) return 0.0;
        double ahead = Math.max(-0.1, Math.min(0.1, (t - ns) / 1e9));
        return publishedAngleDeg + publishedRateDegS * ahead;
    }

    /** Turret speed, DEGREES/SECOND, from the latest reading; 0 if none recent. */
    public static double publishedRateDegS(long t) {
        long ns = publishedNs;
        if (ns == 0 || Math.abs(t - ns) > 500_000_000L) return 0.0;
        return publishedRateDegS;
    }

    // ---- camera geometry (chassis- or TURRET-mounted camera, TurretConstants.CAMERA_ON_TURRET) ----

    /**
     * SDK ftcPose (x right, y out of the lens, z up) to the MOUNT frame {forward, left, up}: the
     * camera's pitch / roll / yaw undone, no position added. Yaw is relative to the BARREL when the
     * camera is on the turret, to robot forward when it is on the chassis.
     */
    public static double[] cameraToMount(double xRight, double yOut, double zUp) {
        double f = yOut, l = -xRight, u = zUp;
        double roll = Math.toRadians(TurretConstants.CAMERA_MOUNT_ROLL_DEG);
        double l1 = l * Math.cos(roll) - u * Math.sin(roll);
        double u1 = l * Math.sin(roll) + u * Math.cos(roll);
        double pitch = Math.toRadians(TurretConstants.CAMERA_MOUNT_PITCH_DEG);
        double f2 = f * Math.cos(pitch) - u1 * Math.sin(pitch);
        double u2 = f * Math.sin(pitch) + u1 * Math.cos(pitch);
        double yaw = Math.toRadians(TurretConstants.CAMERA_MOUNT_YAW_DEG);
        double f3 = f2 * Math.cos(yaw) - l1 * Math.sin(yaw);
        double l3 = f2 * Math.sin(yaw) + l1 * Math.cos(yaw);
        return new double[]{f3, l3, u2};
    }

    /**
     * MOUNT frame point {forward, left} to the ROBOT frame. Turret camera: offset from the turret
     * pivot (TURRET_CAMERA_FORWARD/LEFT_IN), turned by the barrel direction, plus the pivot position.
     * Chassis camera: plus CAMERA_OFFSET_X/Y_IN.
     * @param barrelDeg barrel direction from robot forward, DEGREES (turret angle + TURRET_MOUNT_OFFSET_DEG
     *                  + any aim correction); ignored for a chassis camera
     */
    public static double[] mountToRobot(double f, double l, double barrelDeg) {
        if (!TurretConstants.CAMERA_ON_TURRET) {
            return new double[]{f + TurretConstants.CAMERA_OFFSET_X_IN, l + TurretConstants.CAMERA_OFFSET_Y_IN};
        }
        double tf = f + TurretConstants.TURRET_CAMERA_FORWARD_IN, tl = l + TurretConstants.TURRET_CAMERA_LEFT_IN;
        double b = Math.toRadians(barrelDeg), c = Math.cos(b), sn = Math.sin(b);
        return new double[]{TurretConstants.TURRET_PIVOT_X_IN + c * tf - sn * tl,
                TurretConstants.TURRET_PIVOT_Y_IN + sn * tf + c * tl};
    }

    /** Direction the camera looks, from robot forward, DEGREES (for "should this CELL be in view"). */
    public static double cameraYawFromRobotDeg(double barrelDeg) {
        return TurretConstants.CAMERA_MOUNT_YAW_DEG + (TurretConstants.CAMERA_ON_TURRET ? barrelDeg : 0.0);
    }

    public static double normalizeDeg(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d <= -180.0) d += 360.0;
        return d;
    }

    // =============================================================================================
    // Commanding - call update() once per loop after setting the target
    // =============================================================================================

    /**
     * Where the turret should point and how fast that point is moving.
     * @param deg   turret angle, DEGREES (clamped to the travel limits)
     * @param ffDegS feedforward, DEGREES/SECOND: how fast {@code deg} is changing right now
     */
    public void setTarget(double deg, double ffDegS) {
        double clamped = clampAngle(deg);
        lastCommandClamped = Math.abs(clamped - deg) > 1e-6;
        targetDeg = clamped;
        this.ffDegS = lastCommandClamped ? 0.0 : ffDegS;
        manual = false;
    }

    /** Hold an angle (e.g. 0 = forward for the autos that shoot straight ahead). Call every loop. */
    public void hold(double deg) {
        setTarget(deg, 0.0);
        update();
    }

    /** Open-loop power, for the tuning opmode. Still stops at the travel limits. */
    public void setManualPower(double power) {
        manual = true;
        manualPower = power;
    }

    /** Old API: point at an angle now. Returns the angle actually commanded. */
    public double setOutputAngleDeg(double deg) {
        setTarget(deg, 0.0);
        update();
        return targetDeg;
    }

    public void center() {
        setOutputAngleDeg(0.0);
    }

    /** Reads the encoder only, never powers the motor (INIT: nothing may move before START). */
    public void refresh() {
        if (motor == null) return;
        readEncoder();
    }

    private void readEncoder() {
        // The SDK's REVERSE direction negates the encoder too: undo that, so TURRET_MOTOR_REVERSED flips
        // only the motor and TURRET_ENCODER_REVERSED only the encoder (two independent checks).
        // A separate port is read with its own (unchanged) direction, so only TURRET_ENCODER_REVERSED applies.
        boolean flip = TurretConstants.TURRET_ENCODER_REVERSED
                ^ (!separateEncoderPort && TurretConstants.TURRET_MOTOR_REVERSED);
        double tpd = ticksPerDeg() * (flip ? -1.0 : 1.0);
        long now = System.nanoTime();
        int pos = encoder.getCurrentPosition() - (separateEncoderPort ? encoderZeroTicks : 0);
        double vel = encoder.getVelocity();
        // The hub sends velocity as 16 bits: past 32767 counts/s (~216 deg/s with the Through Bore) it
        // wraps. Unwrap it with the speed from the position change (as Road Runner's OverflowEncoder).
        if (lastPosNs != 0 && now > lastPosNs) {
            double est = (pos - lastPosTicks) / ((now - lastPosNs) / 1e9);
            vel += Math.round((est - vel) / 65536.0) * 65536.0;
        }
        lastPosTicks = pos;
        lastPosNs = now;
        rawTicks = pos;
        angleDeg = pos / tpd;
        velocityDegS = vel / tpd;
        publishedAngleDeg = angleDeg;
        publishedRateDegS = velocityDegS;
        publishedNs = now;
    }

    /** Raw encoder count (as of the last refresh/update), for the hand-turn check. */
    public int getRawTicks() {
        return rawTicks;
    }

    /** true = the motor coasts at power 0 (turn it by hand in INIT); false = BRAKE (normal). */
    public void setFloat(boolean coast) {
        if (motor != null) motor.setZeroPowerBehavior(coast ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** The runaway guard stopped the turret (see update); cleared by rezero() or clearRunaway(). */
    public boolean isRunawayTripped() {
        return runawayTripped;
    }

    public void clearRunaway() {
        runawayTripped = false;
        runawayWatching = false;
    }

    /** Reads the encoder and writes the motor power. Once per loop. */
    public void update() {
        if (motor == null) return;
        readEncoder();

        double power;
        if (runawayTripped) {
            power = 0.0;
        } else if (manual) {
            power = manualPower;
        } else {
            double err = targetDeg - angleDeg;
            double mag = Math.abs(err);
            // SETTLE HYSTERESIS (anti-buzz): a still target, once reached (inside TURRET_DEADBAND_DEG), is
            // left alone - motor braked at 0 - until the error grows past TURRET_HOLD_REENGAGE_DEG. Without
            // it the friction kick fires the moment the error leaves the deadband and the gear backlash
            // turns that into a fast buzz around the target.
            boolean stillTarget = Math.abs(ffDegS) < TurretConstants.TURRET_HOLD_STILL_RATE_DEG_S;
            if (!stillTarget) settled = false;
            else if (mag < TurretConstants.TURRET_DEADBAND_DEG) settled = true;
            else if (mag > Math.max(TurretConstants.TURRET_DEADBAND_DEG, TurretConstants.TURRET_HOLD_REENGAGE_DEG)) settled = false;
            if (settled) {
                // HOLD PRELOAD: a small push toward the target, kept below what moves the turret, so
                // the gears stay loaded and the turret does not spring back through the slack.
                power = Math.max(-TurretConstants.TURRET_HOLD_MAX_POWER,
                        Math.min(TurretConstants.TURRET_HOLD_MAX_POWER, TurretConstants.TURRET_HOLD_KP_POWER * err));
            } else {
                double vFb = mag < TurretConstants.TURRET_DEADBAND_DEG ? 0.0
                        : Math.min(TurretConstants.TURRET_MAX_VEL_DEG_S,
                        Math.min(Math.sqrt(2.0 * TurretConstants.TURRET_DECEL_DEG_S2 * mag),
                                TurretConstants.TURRET_POS_KP * mag));
                double vCmd = ffDegS + Math.copySign(vFb, err);
                power = TurretConstants.TURRET_KV * vCmd
                        + TurretConstants.TURRET_KVEL * (vCmd - velocityDegS);
                // BRAKING: moving the same way but FASTER than planned (arriving too fast) - push back,
                // so it slows on the planned curve instead of coasting past. Never adds drive.
                double over = velocityDegS - vCmd;
                if (Math.signum(velocityDegS) == Math.signum(vCmd) && Math.abs(velocityDegS) > Math.abs(vCmd)
                        && Math.signum(over) == Math.signum(velocityDegS)) {
                    power -= TurretConstants.TURRET_BRAKE_KVEL * over;
                }
                if (Math.abs(vCmd) > 1e-6) {
                    // KS TAPER (anti-buzz): near a still target the friction kick shrinks with the error, so a
                    // small correction creeps in instead of being kicked past the target.
                    double ks = TurretConstants.TURRET_KS;
                    if (stillTarget && TurretConstants.TURRET_KS_TAPER_DEG > 1e-6) {
                        ks *= Math.min(1.0, Math.max(TurretConstants.TURRET_KS_TAPER_MIN, mag / TurretConstants.TURRET_KS_TAPER_DEG));
                    }
                    power += Math.copySign(ks, vCmd);
                }
            }
        }
        double max = TurretConstants.TURRET_MAX_POWER;
        power = Math.max(-max, Math.min(max, power));
        // Never drive further out once past a limit (an overshoot, or a turret moved by hand).
        double over = TurretConstants.TURRET_LIMIT_OVERSHOOT_DEG;
        if (angleDeg >= maxAngleDeg() + (manual ? 0.0 : over) && power > 0) power = 0.0;
        if (angleDeg <= minAngleDeg() - (manual ? 0.0 : over) && power < 0) power = 0.0;

        // RUNAWAY GUARD: power pushes toward the target but the turret SPEEDS UP moving AWAY from it and
        // the error has grown TURRET_RUNAWAY_DEG - the encoder reads the opposite way to the motor (or
        // belongs to another motor). Cut the power and latch, instead of driving into the cable / hard
        // stop. A turret that is only BRAKING after the target jumped to the other side (it slows down
        // while moving away) never trips it, however far it coasts.
        if (!manual && !runawayTripped && TurretConstants.TURRET_RUNAWAY_GUARD) {
            double err = targetDeg - angleDeg;
            double awaySpeed = -Math.signum(err) * velocityDegS;
            boolean pushingIn = Math.abs(power) >= 0.05 && Math.signum(power) == Math.signum(err);
            boolean movingAway = awaySpeed > 10.0;
            // A new watch after the target flips to the other side or jumps: the old speed belongs to
            // the old target and must not count as "speeding up away" from the new one.
            boolean targetFlipped = Math.signum(err) != runawayErrSign
                    || Math.abs(targetDeg - runawayLastTarget) > TurretConstants.TURRET_RUNAWAY_TARGET_JUMP_DEG;
            runawayErrSign = Math.signum(err);
            runawayLastTarget = targetDeg;
            if (pushingIn && movingAway && !targetFlipped) {
                if (!runawayWatching) {
                    runawayWatching = true;
                    runawayStartErr = Math.abs(err);
                    runawayMinAwaySpeed = awaySpeed;
                } else {
                    runawayMinAwaySpeed = Math.min(runawayMinAwaySpeed, awaySpeed);
                    boolean speedingUp = awaySpeed > runawayMinAwaySpeed + TurretConstants.TURRET_RUNAWAY_SPEEDUP_DEG_S;
                    if (speedingUp && Math.abs(err) - runawayStartErr > TurretConstants.TURRET_RUNAWAY_DEG) {
                        runawayTripped = true;
                    }
                }
            } else {
                runawayWatching = false;
            }
        }
        if (runawayTripped) power = 0.0;

        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) > 0.004 || (power == 0.0 && lastPower != 0.0)) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    public void stop() {
        manual = true;
        manualPower = 0.0;
        if (motor != null) motor.setPower(0.0);
        lastPower = 0.0;
    }

    // =============================================================================================
    // Measuring
    // =============================================================================================

    /** Turret angle from the encoder (as of the last update()), DEGREES. */
    public double getAngleDeg() {
        return angleDeg;
    }

    public double getMeasuredAngleDeg() {
        return motor == null ? Double.NaN : angleDeg;
    }

    public double getVelocityDegS() {
        return velocityDegS;
    }

    /** Power written to the motor last, -1..1 (0 before the first write). */
    public double getLastPower() {
        return Double.isNaN(lastPower) ? 0.0 : lastPower;
    }

    public double getTargetDeg() {
        return targetDeg;
    }

    public double getCommandedAngleDeg() {
        return targetDeg;
    }

    public boolean hasEncoder() {
        return motor != null;
    }

    /** The last target was outside the travel limits and was clamped (the chassis has to turn). */
    public boolean wasLastCommandClamped() {
        return lastCommandClamped;
    }

    /** Within the on-target tolerance of the target and not swinging past it. */
    public boolean onTarget() {
        return motor != null && !manual
                && Math.abs(targetDeg - angleDeg) <= TurretConstants.AIM_READY_TOLERANCE_DEG
                && Math.abs(velocityDegS - ffDegS) <= TurretConstants.TURRET_ON_TARGET_MAX_RATE_DEG_S;
    }

    /** Within TURRET_HARD_STOP_MARGIN_DEG of a travel limit. */
    public boolean isAtHardStop() {
        return angleDeg >= maxAngleDeg() - TurretConstants.TURRET_HARD_STOP_MARGIN_DEG
                || angleDeg <= minAngleDeg() + TurretConstants.TURRET_HARD_STOP_MARGIN_DEG;
    }

    public boolean isHardwareOk() {
        return motor != null;
    }

    public String getHardwareFault() {
        return hardwareFault;
    }

    /** TeleOp kept the zero an auto set earlier this session instead of resetting it. */
    public boolean keptAutoZero() {
        return keptZero;
    }

    /** Reset the encoder here: the turret must be facing its zero (forward) right now. */
    public void rezero() {
        if (motor == null) return;
        resetEncoderHere();
        zeroedThisSession = true;
        zeroFromAuto = false;
        keptZero = false;
        angleDeg = 0.0;
        targetDeg = 0.0;     // the old target was in the old zero's frame
        trackChosenDeg = 0.0;
        settled = false;
        wrapWaiting = false;
        lastPower = Double.NaN;
        clearRunaway();
    }

    public void telemetry() {
        if (telemetry == null) return;
        if (motor == null) {
            telemetry.addData("Turret", "MISSING - " + hardwareFault);
            return;
        }
        if (runawayTripped) {
            telemetry.addLine("TURRET STOPPED - RUNAWAY: it moved AWAY from its target while pushed toward it. "
                    + "Encoder reads opposite to the motor (flip TurretConstants.TURRET_ENCODER_REVERSED) or is on another port.");
        }
        telemetry.addData("Turret", "%.1f deg (target %.1f%s)  %.0f deg/s  power %.2f%s",
                angleDeg, targetDeg, lastCommandClamped ? ", AT LIMIT" : "", velocityDegS,
                Double.isNaN(lastPower) ? 0.0 : lastPower, onTarget() ? "  ON TARGET" : "");
    }

    // =============================================================================================
    // Aim geometry - shared by the teleop and the autos
    // =============================================================================================

    /** Field position of the turret pivot for a robot pose, INCHES. */
    public static double[] pivotField(Pose2d pose) {
        double h = pose.heading.toDouble(), c = Math.cos(h), s = Math.sin(h);
        double px = TurretConstants.TURRET_PIVOT_X_IN, py = TurretConstants.TURRET_PIVOT_Y_IN;
        return new double[]{pose.position.x + c * px - s * py, pose.position.y + s * px + c * py};
    }

    /**
     * Turret angle that puts the shot line through the field point (tx, ty), DEGREES, normalized to
     * (-180, 180] (not yet clamped to the travel limits). Accounts for the pivot being off robot
     * centre and for a shot line that does not pass through the pivot (TURRET_SHOT_LATERAL_IN).
     */
    public static double aimAngleDeg(Pose2d pose, double tx, double ty) {
        double[] p = pivotField(pose);
        double dx = tx - p[0], dy = ty - p[1];
        double r = Math.max(1e-6, Math.hypot(dx, dy));
        double lat = TurretConstants.TURRET_SHOT_LATERAL_IN;
        double correction = Math.abs(lat) < r ? Math.asin(lat / r) : 0.0;
        double shotRobot = Math.atan2(dy, dx) - pose.heading.toDouble() - correction;
        return normalizeDeg(Math.toDegrees(shotRobot) - TurretConstants.TURRET_MOUNT_OFFSET_DEG);
    }

    /**
     * How fast {@link #aimAngleDeg} is changing, DEGREES/SECOND, for a robot moving at field
     * velocity (vx, vy) in/s and turning at omega rad/s CCW: the bearing rate minus the turn.
     */
    public static double aimRateDegS(Pose2d pose, double tx, double ty, double vx, double vy, double omega) {
        double[] p = pivotField(pose);
        double dx = tx - p[0], dy = ty - p[1];
        double r2 = Math.max(1.0, dx * dx + dy * dy);
        return Math.toDegrees((dy * vx - dx * vy) / r2 - omega);
    }

    /** Distance the ball flies from the shooter exit to (tx, ty) once aimed, INCHES. */
    public static double exitDistanceIn(Pose2d pose, double tx, double ty) {
        double[] p = pivotField(pose);
        double r = Math.hypot(tx - p[0], ty - p[1]);
        double lat = TurretConstants.TURRET_SHOT_LATERAL_IN;
        return Math.sqrt(Math.max(0.0, r * r - lat * lat)) - TurretConstants.TURRET_EXIT_FORWARD_IN;
    }

    /**
     * The equivalent of {@code desiredDeg} (+-360, +-720) nearest {@code currentDeg}, ignoring the
     * travel limits.
     */
    public static double unwrapNear(double desiredDeg, double currentDeg) {
        double best = desiredDeg;
        for (double k = -720.0; k <= 720.0; k += 360.0) {
            if (Math.abs(desiredDeg + k - currentDeg) < Math.abs(best - currentDeg)) best = desiredDeg + k;
        }
        return best;
    }

    /**
     * The equivalent of {@code desiredDeg} (+-360, +-720) INSIDE the travel limits nearest
     * {@code currentDeg}, or NaN if no equivalent fits (only possible with TURRET_LIMIT_DEG < 180).
     */
    public static double reachableNear(double desiredDeg, double currentDeg) {
        double d = normalizeDeg(desiredDeg), best = Double.NaN;
        for (double k = -720.0; k <= 720.0; k += 360.0) {
            double c = d + k;
            if (c < minAngleDeg() - 1e-9 || c > maxAngleDeg() + 1e-9) continue;
            if (Double.isNaN(best) || Math.abs(c - currentDeg) < Math.abs(best - currentDeg)) best = c;
        }
        return best;
    }

    /** The turret can point in this direction (some equivalent of it is inside the travel). */
    public static boolean canReach(double desiredDeg) {
        return !Double.isNaN(reachableNear(desiredDeg, 0.0));
    }

    // ---- 360 (cable-limited) tracking -----------------------------------------------------------

    private boolean wrapWaiting = false;
    private long wrapWaitStartNs = 0L;
    private String wrapNote = "";
    private double trackChosenDeg = 0.0;

    /**
     * Track an aim direction with the FULL travel (TURRET_LIMIT_DEG 180 = one whole turn, cable
     * limited, no slip ring). Every direction is reachable, but at the back of the robot (+180 /
     * -180) the cable forces a choice: keep going a little past the limit (impossible) or swing the
     * long way round. This picks, every loop:
     * <ul>
     *   <li>the equivalent of {@code desiredDeg} inside the travel nearest the current target
     *       (with a travel over 180 each way, the overlap is used without swinging);</li>
     *   <li>while the aim has only just crossed behind the robot (at most TURRET_UNWRAP_HYST_DEG past
     *       the limit) AND is still moving (|ffDegS| >= TURRET_WRAP_WAIT_MIN_RATE_DEG_S) the turret
     *       WAITS at the limit, for at most TURRET_WRAP_WAIT_MAX_S, because a target wobbling across
     *       the back must not swing it 360 back and forth; the chassis assist (teleop) can turn the
     *       robot to bring it back in;</li>
     *   <li>otherwise (aim still, too far past, or waited long enough) it SWINGS the long way at
     *       once - so a stationary shot near +-180 is never left clamped off target.</li>
     * </ul>
     * Call instead of setTarget, then update().
     */
    public void track(double desiredDeg, double ffDegS) {
        double ref = manual ? angleDeg : targetDeg;
        double reach = reachableNear(desiredDeg, ref);
        double twin = unwrapNear(normalizeDeg(desiredDeg), ref);
        double chosen;
        if (Double.isNaN(reach)) {
            chosen = twin;   // dead zone (travel < 180 each way): clamped at the limit, chassis assist
            wrapWaiting = false;
            wrapNote = "dead zone";
        } else if (Math.abs(twin - reach) < 1e-6) {
            chosen = reach;
            wrapWaiting = false;
            wrapNote = "";
        } else {
            double past = Math.max(twin - maxAngleDeg(), minAngleDeg() - twin);
            long now = System.nanoTime();
            if (!wrapWaiting) wrapWaitStartNs = now;
            boolean wait = past <= TurretConstants.TURRET_UNWRAP_HYST_DEG
                    && Math.abs(ffDegS) >= TurretConstants.TURRET_WRAP_WAIT_MIN_RATE_DEG_S
                    && (now - wrapWaitStartNs) / 1e9 <= TurretConstants.TURRET_WRAP_WAIT_MAX_S;
            if (wait) {
                chosen = twin;
                wrapWaiting = true;
                wrapNote = String.format("waiting at the cable limit (%.0f deg past)", past);
            } else {
                chosen = reach;
                wrapWaiting = false;
                wrapNote = "swinging round";
            }
        }
        trackChosenDeg = chosen;
        setTarget(chosen, ffDegS);
    }

    /** track()'s last choice BEFORE clamping (beyond the limit while waiting there), DEGREES. */
    public double getTrackChosenDeg() {
        return trackChosenDeg;
    }

    /** The turret is waiting at the cable limit for a target just behind the robot (see track). */
    public boolean isWrapWaiting() {
        return wrapWaiting;
    }

    /** What track() decided at the back of the robot, for telemetry ("" = nothing special). */
    public String wrapNote() {
        return wrapNote;
    }

    /** Within {@code tolDeg} of the target and turning within the on-target rate of the target's own rate. */
    public boolean onTargetWithin(double tolDeg) {
        return motor != null && !manual && !lastCommandClamped
                && Math.abs(targetDeg - angleDeg) <= tolDeg
                && Math.abs(velocityDegS - ffDegS) <= TurretConstants.TURRET_ON_TARGET_MAX_RATE_DEG_S;
    }

    /**
     * Degrees the chassis has to turn (CCW +) to bring a turret target that is OUTSIDE the travel
     * back inside it by TURRET_CHASSIS_ASSIST_MARGIN_DEG; 0 for any target inside the travel. With the
     * 360 travel that only happens while track() waits at the cable limit (or in a dead zone with a
     * smaller TURRET_LIMIT_DEG), so the chassis turn replaces the long swing round.
     */
    public static double chassisExcessDeg(double targetDeg) {
        double m = TurretConstants.TURRET_CHASSIS_ASSIST_MARGIN_DEG;
        if (targetDeg > maxAngleDeg()) return targetDeg - (maxAngleDeg() - m);
        if (targetDeg < minAngleDeg()) return targetDeg - (minAngleDeg() + m);
        return 0.0;
    }
}
