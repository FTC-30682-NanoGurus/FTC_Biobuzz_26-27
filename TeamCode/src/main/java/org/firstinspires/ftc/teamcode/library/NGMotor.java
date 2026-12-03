package org.firstinspires.ftc.teamcode.library;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import static java.lang.Thread.sleep;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.concurrent.TimeUnit;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.util.Range;

public class NGMotor extends Subsystem {
    DcMotorEx pid_motor;

    private boolean on = true;
    public int targetPos = 0;
    private int startPos = 0;
    public double P = 0.0005, I = 0.0002, D = 0;
    public  double F = 0;
    double error, lastError;
    private boolean reversed_encoder = false;
    public boolean manual = false;
    private boolean reached = false;
    private boolean useMotionProfile = false;

    private boolean motionProfileOverride = false;

    public boolean alternate = false;

    private AlternateEncoder alternateEncoder;
    private int distance = 0;
    private ElapsedTime timer;
    private double time_passed = 0, time_stop = 0, time_started = 0;
    public int maxHardstop = 10000;
    private String name = "";
    public int minHardstop = 0;
    private double holding_power = 0;
    private double max_integral_component = 0.3;
    private double out = 0;
    private double completed_time = 0;
    private int reached_range = 10;
    private double integralSum = 0;

    private double MAX_VEL = 1;
    private double MAX_ACCEL = 1;

    private double MAX_DECEL = -1;

    private double manual_power_time = 0;
    private boolean waiting_for_manual = false;

    private boolean exit_with_time = false;

    private boolean low_external_hardstop = false;
    private boolean high_external_hardstop = false;

    public boolean power_damp = false;
    private double power_damp_coefficient = 0.7;
    private double previous_power = 0;
    private double compensation_power = 0;

    private double motion_profile_exit_time = 0;

    private double caching_tolerance = 0.005;
    private double cached_power = Double.NaN;
    public double targetVelocity = 0.0; //flywheel target velocity
    private double kP, kI, kD, kF;      //PIDF for flywheels

    private double flywheelIntegralSum = 0;
    private double flywheelLastError = 0;
    HardwareMap hardwareMap;
    private ElapsedTime pidTimer = new ElapsedTime();
    Telemetry telemetry;

    //Flywheel PIDF Controller Constants
    double kP_Recovery = 0.0076;//0.008
    double kP_Stable  = 0.00071;//0.0008
    public static double kLoad = 0.8;
//0.000408
    //0.0007
    double ALPHA = 0.7;
    double RECOVERY_THRESHOLD = 80.0;
    double lastSmoothVelocity = 0.0;

    ElapsedTime feederTimer = new ElapsedTime();
    boolean wasFeederActive = false; // Tracks state changes
    public static double kRamp = 1.0;

    // --- Voltage sensor caching -------------------------------------------------------------
    // getVoltage() is a LynxGetADC command: a real hub round trip that the bulk read does NOT
    // cover. Battery voltage does not move meaningfully inside one control loop, so we resolve
    // the sensor once and re-read it on a timer instead of every single updateFlywheels() call.
    private VoltageSensor voltageSensor = null;
    private double cachedVoltage = 12.0;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    /** How often to actually hit the hub for battery voltage. Set to 0 to read every call. */
    public static double VOLTAGE_REFRESH_MS = 250.0;

    /** Set false to skip this motor's per-loop telemetry writes (string building + boxing). */
    private boolean telemetryEnabled = true;

    public void setTelemetryEnabled(boolean on) {
        this.telemetryEnabled = on;
    }

    private double getBatteryVoltage() {
        if (voltageSensor == null) {
            if (hardwareMap == null) return cachedVoltage; // ctor without a hardwareMap
            voltageSensor = hardwareMap.voltageSensor.iterator().next();
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
            return cachedVoltage;
        }
        if (voltageTimer.milliseconds() >= VOLTAGE_REFRESH_MS) {
            double v = voltageSensor.getVoltage();
            if (v > 0) cachedVoltage = v; // never divide by a bogus 0 reading
            voltageTimer.reset();
        }
        return cachedVoltage;
    }

    public NGMotor(HardwareMap hardwareMap, Telemetry telemetry, String name) {
        this.telemetry = telemetry;
        this.name = name;
        this.hardwareMap = hardwareMap;
        pid_motor = hardwareMap.get(DcMotorEx.class, name);

        pid_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pid_motor.setDirection(DcMotor.Direction.FORWARD);

        timer = new ElapsedTime();
    }

    public void setCustomVelocityPID(double targetVel, double P, double I, double D, double F) {
        this.targetVelocity = targetVel;
        this.kP = P;
        this.kI = I;
        this.kD = D;
        this.kF = F;

        this.flywheelIntegralSum = 0;
        this.flywheelLastError = 0;
        this.pidTimer.reset();
    }

    // =============================================================================================
    // SHOT CONTROL (FlywheelShotControl): velocity-gated + predictive load boost, overshoot brake,
    // hold integral, ball detection. Off by default so every opmode that has not asked for it runs
    // the original law below unchanged.
    // =============================================================================================
    private boolean shotControl = false;
    private double accelEst = 0.0, holdIntegral = 0.0, rampSeconds = 0.0;
    private boolean shotFirstLoop = true;
    private final ElapsedTime holdoffTimer = new ElapsedTime();
    private boolean ballArmed = false, inDip = false;
    private int ballCount = 0;
    private double dipDepth = 0.0, lastDipDepth = 0.0, overshootPeak = 0.0, lastOvershoot = 0.0;

    /** Last-loop values for dashboard graphs / tuning (valid in both control laws). */
    private double lastRaw, lastSmooth, lastPredicted, lastErr, lastP, lastI, lastF, lastLoad,
            lastLoadGate, lastPower, lastVolts = 12.0;
    private boolean lastBrake = false, lastFeeding = false;

    /** true = updateFlywheels uses the FlywheelShotControl features (read live every loop). */
    public void setShotControl(boolean on) {
        if (on != shotControl) shotFirstLoop = true;
        shotControl = on;
    }
    public boolean isShotControl() { return shotControl; }

    // =============================================================================================
    // SPIN-UP MODE (FlywheelSpinUp): full power until the wheel is about to reach target. Off by
    // default; works with both control laws.
    // =============================================================================================
    private boolean spinUpMode = false, spinningUp = false, spinFirstLoop = true;
    private double spinPrevSmooth = 0.0, spinAccel = 0.0;
    private int spinLoops = 0;

    /** true = full power from rest until the predicted speed is within FlywheelSpinUp.EXIT_BELOW_TPS of target. */
    public void setSpinUpMode(boolean on) {
        if (on == spinUpMode) return;
        spinUpMode = on;
        spinningUp = false;
        spinFirstLoop = true;
    }
    public boolean isSpinningUp() { return spinningUp; }

    /** Updates the spin-up state from this loop's filtered speed; true = send full power this loop. */
    private boolean spinUpActive(double smooth, double dt, double target, boolean feeding) {
        if (spinFirstLoop || dt > 0.1 || spinPrevSmooth == 0.0) {
            spinAccel = 0.0;
            spinFirstLoop = false;
            spinLoops = 0;
        } else {
            spinLoops++;
            double a = Range.clip(FlywheelSpinUp.ACCEL_ALPHA, 0.0, 1.0);
            spinAccel = a * ((smooth - spinPrevSmooth) / dt) + (1 - a) * spinAccel;
        }
        spinPrevSmooth = smooth;
        if (!spinUpMode || !FlywheelSpinUp.ENABLED || feeding || target <= 0) {
            spinningUp = false;
            return false;
        }
        // the first few loops after a filter reset the filtered speed is still catching up with the
        // real one, so its slope is not acceleration: no prediction until it has settled
        double accel = spinLoops >= 3 ? Math.max(0.0, spinAccel) : 0.0;
        double predicted = smooth + accel * FlywheelSpinUp.LOOKAHEAD_S;
        if (!spinningUp && target - smooth > FlywheelSpinUp.ENTER_BELOW_TPS) spinningUp = true;
        if (spinningUp && target - predicted <= FlywheelSpinUp.EXIT_BELOW_TPS) spinningUp = false;
        return spinningUp;
    }
    /** Forget the learned hold integral (e.g. after a big target change). */
    public void resetHoldIntegral() { holdIntegral = 0.0; }

    public double getLastRawVelocity() { return lastRaw; }
    public double getLastSmoothVelocity() { return lastSmooth; }
    public double getLastPredictedVelocity() { return lastPredicted; }
    public double getLastAccel() { return accelEst; }
    public double getLastError() { return lastErr; }
    public double getLastPTerm() { return lastP; }
    public double getLastITerm() { return lastI; }
    public double getLastFTerm() { return lastF; }
    /** Load boost actually applied this loop (after the velocity gate), power. */
    public double getLastLoadTerm() { return lastLoad; }
    /** 0..1 fraction of the boost the velocity gate let through (1 with the gate off). */
    public double getLastLoadGate() { return lastLoadGate; }
    /** Power sent to the motor (after voltage compensation and clipping). */
    public double getLastPower() { return lastPower; }
    public double getLastVoltage() { return lastVolts; }
    public boolean isBrakeActive() { return lastBrake; }
    public double getHoldIntegral() { return holdIntegral; }
    /** Balls detected (velocity dips) since feeding last started. */
    public int getBallCount() { return ballCount; }
    /** Deepest raw dip below target of the last finished ball, tps. */
    public double getLastDipDepth() { return lastDipDepth; }
    /** Deepest dip of the ball in the wheel right now (0 when none), tps. */
    public double getCurrentDipDepth() { return inDip ? dipDepth : 0.0; }
    /** Largest overshoot above target since the last ball recovered, tps. */
    public double getLastOvershoot() { return Math.max(lastOvershoot, overshootPeak); }

    public void updateFlywheels(boolean isFeederActive) {
        if (shotControl) {
            updateFlywheelsShotControl(isFeederActive);
            return;
        }

        double rawVelocity = pid_motor.getVelocity();
        double currentVoltage = getBatteryVoltage();
        double loopTime = pidTimer.seconds();
        pidTimer.reset();

        if (loopTime <= 0) loopTime = 0.001;

        double smoothVelocity = (ALPHA * rawVelocity) + ((1 - ALPHA) * lastSmoothVelocity);
        lastSmoothVelocity = smoothVelocity;

        double error = targetVelocity - smoothVelocity;

        double P_Term;
        if (error > RECOVERY_THRESHOLD) {
            P_Term = error * kP_Recovery;
        } else {
            P_Term = error * kP_Stable;
        }

        if (Math.abs(error) < RECOVERY_THRESHOLD) {
            flywheelIntegralSum += error * loopTime;
        } else {
            flywheelIntegralSum = 0;
        }

        double maxISum = (kI != 0) ? 0.1 / kI : 0;
        if (flywheelIntegralSum > maxISum) flywheelIntegralSum = maxISum;
        if (flywheelIntegralSum < -maxISum) flywheelIntegralSum = -maxISum;

        double I_Term = kI * flywheelIntegralSum;

        double derivative = (error - flywheelLastError) / loopTime;
        flywheelLastError = error;
        double D_Term = kD * derivative;

        double F_Term = kF * targetVelocity;

        double Load_Term = 0;
        if (isFeederActive) {
            // Timer reset
            if (!wasFeederActive) {
                feederTimer.reset();
                wasFeederActive = true;
            }

            // Base boost + (Extra boost * seconds held)
            Load_Term = kLoad + (feederTimer.seconds() * kRamp);

        } else {
            // Reset state when not shooting
            wasFeederActive = false;
            Load_Term = 0;
        }

        double calculatedPower = P_Term + I_Term + D_Term + F_Term + Load_Term;

        double compensatedPower = calculatedPower * (12.0 / currentVoltage);

        double finalPower = Range.clip(compensatedPower, -1.0, 1.0);
        if (spinUpActive(smoothVelocity, loopTime, targetVelocity, isFeederActive)) finalPower = 1.0;
        pid_motor.setPower(finalPower);
        lastRaw = rawVelocity; lastSmooth = smoothVelocity; lastPredicted = smoothVelocity; lastErr = error;
        lastP = P_Term; lastI = I_Term; lastF = F_Term; lastLoad = Load_Term; lastLoadGate = 1.0;
        lastPower = finalPower; lastVolts = currentVoltage; lastBrake = false; lastFeeding = isFeederActive;

        // Tuning Telemetry
        if (telemetryEnabled) {
            telemetry.addData("Current Velocity", rawVelocity);
            telemetry.addData("Error", error);
            telemetry.addData("FeedForward Power: ", Load_Term * 500);
            //telemetry.addData("Load Boost", isFeederActive ? "ACTIVE" : "OFF");
        }
    }

    private void updateFlywheelsShotControl(boolean feeding) {
        double raw = pid_motor.getVelocity();
        double volts = getBatteryVoltage();
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0) dt = 0.001;
        double target = targetVelocity;

        // ---- filtered velocity + acceleration estimate ---------------------------------------
        double prevSmooth = lastSmoothVelocity;
        double smooth = (ALPHA * raw) + ((1 - ALPHA) * prevSmooth);
        lastSmoothVelocity = smooth;
        if (shotFirstLoop || dt > 0.1 || prevSmooth == 0.0) {
            accelEst = 0.0;      // no history (just armed / filter reset / long stall): no prediction
            shotFirstLoop = false;
        } else {
            double a = Range.clip(FlywheelShotControl.ACCEL_ALPHA, 0.0, 1.0);
            accelEst = a * ((smooth - prevSmooth) / dt) + (1 - a) * accelEst;
        }
        // only a RISING wheel is extrapolated: that is the overshoot case, and it can only make the
        // boost cut earlier, never fire on noise
        double predicted = FlywheelShotControl.LOAD_PREDICTIVE_CUTOFF
                ? smooth + Math.max(0.0, accelEst) * FlywheelShotControl.LOOKAHEAD_S : smooth;

        double error = target - smooth;

        // ---- P: recovery / stable / overshoot brake ------------------------------------------
        boolean brake = FlywheelShotControl.OVERSHOOT_BRAKE && error < -FlywheelShotControl.OVERSHOOT_BRAKE_DEADBAND_TPS;
        double pTerm;
        if (brake) pTerm = error * FlywheelShotControl.KP_OVERSHOOT;
        else if (error > RECOVERY_THRESHOLD) pTerm = error * kP_Recovery;
        else pTerm = error * kP_Stable;

        // ---- I: original kI (usually 0) + hold integral that freezes during ball dips -------
        // The hold integral is frozen while |error| >= HOLD_I_BAND_TPS (a ball's dip) and for
        // HOLD_I_HOLDOFF_S after it. Gaps between balls are shorter than the holdoff, so it cannot
        // wind up mid-volley, but it keeps holding target once the balls are gone and RT is still
        // held (previously it froze for the whole feed and the wheel drooped ~10 tps after a volley).
        if (Math.abs(error) < RECOVERY_THRESHOLD) flywheelIntegralSum += error * dt;
        else flywheelIntegralSum = 0;
        double maxISum = (kI != 0) ? 0.1 / kI : 0;
        flywheelIntegralSum = Range.clip(flywheelIntegralSum, -maxISum, maxISum);
        double iTerm = kI * flywheelIntegralSum;
        if (Math.abs(error) >= FlywheelShotControl.HOLD_I_BAND_TPS) holdoffTimer.reset();
        if (FlywheelShotControl.HOLD_INTEGRAL) {
            if (holdoffTimer.seconds() >= FlywheelShotControl.HOLD_I_HOLDOFF_S) {
                holdIntegral += FlywheelShotControl.HOLD_KI * error * dt;
                double m = Math.abs(FlywheelShotControl.HOLD_I_MAX_POWER);
                holdIntegral = Range.clip(holdIntegral, -m, m);
            }
            iTerm += holdIntegral;
        }

        double derivative = (error - flywheelLastError) / dt;
        flywheelLastError = error;
        double dTerm = kD * derivative;
        double fTerm = kF * target;

        // ---- load boost: kLoad + kRamp * t, gated on the wheel actually being below target ---
        double gate = 1.0;
        if (FlywheelShotControl.LOAD_VELOCITY_GATE) {
            double taper = Math.max(1e-6, FlywheelShotControl.LOAD_TAPER_TPS);
            gate = Range.clip((target - predicted - FlywheelShotControl.LOAD_CUTOFF_TPS) / taper, 0.0, 1.0);
        }
        double load = 0.0;
        if (feeding) {
            if (!wasFeederActive) {
                feederTimer.reset();
                rampSeconds = 0.0;
                wasFeederActive = true;
                ballCount = 0;
                lastDipDepth = 0.0;
                lastOvershoot = 0.0;
                overshootPeak = 0.0;
            }
            if (!FlywheelShotControl.RAMP_ONLY_WHILE_BOOSTING) rampSeconds = feederTimer.seconds();
            else if (gate > 0.0) rampSeconds += dt;
            load = (kLoad + kRamp * rampSeconds) * gate;
        } else {
            wasFeederActive = false;
        }

        double power = (pTerm + iTerm + dTerm + fTerm + load) * (12.0 / volts);
        double minPower = target > 0 ? Math.max(-1.0, FlywheelShotControl.OVERSHOOT_MIN_POWER) : -1.0;
        power = Range.clip(power, minPower, 1.0);
        if (spinUpActive(smooth, dt, target, feeding)) power = 1.0;
        pid_motor.setPower(power);

        // ---- ball detection on the raw speed (telemetry / graphs) ----------------------------
        double rawErr = target - raw;
        if (!inDip) {
            if (rawErr <= FlywheelShotControl.READY_TOLERANCE_TPS) ballArmed = true;
            overshootPeak = Math.max(overshootPeak, -rawErr);
            if (ballArmed && rawErr >= FlywheelShotControl.BALL_DETECT_DROP_TPS) {
                inDip = true;
                ballArmed = false;
                ballCount++;
                dipDepth = rawErr;
                lastOvershoot = overshootPeak;
                overshootPeak = 0.0;
            }
        } else {
            dipDepth = Math.max(dipDepth, rawErr);
            if (rawErr <= FlywheelShotControl.READY_TOLERANCE_TPS) {
                inDip = false;
                lastDipDepth = dipDepth;
                ballArmed = true;
            }
        }

        lastRaw = raw; lastSmooth = smooth; lastPredicted = predicted; lastErr = error;
        lastP = pTerm; lastI = iTerm; lastF = fTerm; lastLoad = load; lastLoadGate = gate;
        lastPower = power; lastVolts = volts; lastBrake = brake; lastFeeding = feeding;

        if (telemetryEnabled) {
            telemetry.addData("Current Velocity", raw);
            telemetry.addData("Error", error);
            telemetry.addData("FeedForward Power: ", load * 500);
        }
    }

    public void loopTelemetry(double loopMs){
        telemetry.addData("Hz", "%.0f", 1000 / loopMs);
        telemetry.addData("Loop Time", "%.1f ms", loopMs);
    }

    public void addPower(double power){
        compensation_power = power;
    }

    public void setPowerDamp(boolean on){
        power_damp = on;
    }
    public void setExitWithTime(boolean on){
        exit_with_time = on;
    }
    public void setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior zeroPower){
        pid_motor.setZeroPowerBehavior(zeroPower);
    }
    public void enableMotor(boolean on){
        this.on = on;
    }
    public NGMotor(HardwareMap hardwareMap, Telemetry telemetry, String name, ElapsedTime timer) {
        this.telemetry = telemetry;
        this.name = name;
        this.hardwareMap = hardwareMap; // was never assigned here; updateFlywheels() would NPE
        pid_motor = hardwareMap.get(DcMotorEx.class, name);

        pid_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pid_motor.setDirection(DcMotor.Direction.FORWARD);



        this.timer = timer;

    }
    public void setExternalDownHardstop(boolean on){
        low_external_hardstop = on;
    }

    public void setExternalUpHardstop(boolean on){
        high_external_hardstop = on;

    }
    public void setAlternateEncoder(AlternateEncoder alternateEncoder){
        this.alternateEncoder = alternateEncoder;
    }
    public void resetEncoder(){
        pid_motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pid_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
    public void setReachedRange(int range){
        reached_range = range;
    }
    public void setPID(double P, double I, double D){
        this.P = P;
        this.I = I;
        this.D = D;
        this.F = 0;
    }
    public void setPIDF(double P, double I, double D, double F){
        setPID(P,I,D);
        this.F = F;
    }

    public void setMaxIntegral(double max_integral){
        this.max_integral_component = max_integral;
    }
    public void setDirection(DcMotor.Direction power){
        pid_motor.setDirection(power);
    }

    public void setMin(int min){
        minHardstop = min;
    }

    public void setMax(int max){
        maxHardstop = max;
    }
    public void setMaxVelocity(double speed){
        MAX_VEL = speed;
    }
    public void setMaxAcceleration(double accel){
        MAX_ACCEL = accel;
    }

    public void setMaxDeceleration(double decel){ MAX_DECEL = decel;}
    public boolean isBusy(){
        return !(reached);
    }
    public boolean isCompletedFor(double time){
        return !(reached && timer.time(TimeUnit.SECONDS) - completed_time > time);

    }
    @Override
    public void init(){
        pid_motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pid_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pid_motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }
    public double getCurrent(){
        return pid_motor.getCurrent(CurrentUnit.MILLIAMPS);
    }
    public double getCurrentAlert(){
        return pid_motor.getCurrentAlert(CurrentUnit.AMPS);
    }
    public double getVelocity(){
        return pid_motor.getVelocity();
    }
    public void setVelocity(double vel){
        pid_motor.setVelocity(vel);
    }
    @Override
    public void telemetry(){
        telemetry.addData(name + "'s Power", getPower());
        telemetry.addData(name + "'s Position", getCurrentPosition());
        telemetry.addData(name + "'s Target Position", targetPos);
        telemetry.addData(name + "'s Max Hardstop", maxHardstop);
        telemetry.addData(name + "'s Min Hardstop", minHardstop);
        telemetry.addData(name + " Exceeding Constraints", exceedingConstraints());
        telemetry.addData(name + "Power Cache", cached_power);
        telemetry.addData(name + " Busy Status", isBusy());
        telemetry.addData(name + "Current Draw", getCurrent());
        telemetry.addData(name + "Current Cooked", getCurrentAlert());
        telemetry.addData(name + " P", P);
        telemetry.addData(name + " I", I);
        telemetry.addData(name + " D", D);
        telemetry.addData(name + " F", F);


        telemetry.addData(name + "Velocity", getVelocity());
        telemetry.addData("Out Power", out);


    }


    public boolean exceedingConstraints(){
        boolean over_max = getCurrentPosition() > maxHardstop;
        boolean under_min = getCurrentPosition() < minHardstop;
        if (low_external_hardstop && getPower() < 0){
            return true;
        }
        return getPower() > 0 ? over_max : under_min;

    }
    public boolean exceedingConstraints(double power){
        boolean over_max = getCurrentPosition() > maxHardstop;
        boolean under_min = getCurrentPosition() < minHardstop;
        if (low_external_hardstop && power < 0){
            return true;
        }
        if(high_external_hardstop && power > 0){
            return true;
        }
        if (!reversed_encoder) {
            return power > 0 ? over_max : under_min;
        }
        return power < 0 ? over_max : under_min;

    }

    public void setManualPower(double power){
        if(power != 0){
            manual = true;
            waiting_for_manual = false;
            setPower(power);
        }
        if(power == 0 && manual && !waiting_for_manual){
            setPower(0);
            move_async_pid(pid_motor.getCurrentPosition());
            manual_power_time = timer.time();
            waiting_for_manual = true;
            manual = false;

        }
    }
    public void setZeroPowerBehavior_Brake(){
        pid_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    public void setZeroPowerBehavior_Float(){
        pid_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setPower(double power) {
        if(exceedingConstraints(power)) {
            power = 0;
        }
        if (Math.abs(power - cached_power) >= caching_tolerance || (power == 0.0 && cached_power != 0.0) || (power >= 1.0 && !(cached_power >= 1.0)) || (power <= -1.0 && !(cached_power <= -1.0)) || Double.isNaN(cached_power)) {
            pid_motor.setPower(power + holding_power);
            cached_power = power+holding_power;
        }

    }
    public void setDrivePower(double power) {
        if (Math.abs(power - cached_power) >= caching_tolerance || (power == 0.0 && cached_power != 0.0) || (power >= 1.0 && !(cached_power >= 1.0)) || (power <= -1.0 && !(cached_power <= -1.0)) || Double.isNaN(cached_power)) {
            pid_motor.setPower(power + holding_power);
            cached_power = power+holding_power;
        }

    }
    public void setUseMotionProfile(boolean on){
        motionProfileOverride = on;
    }
    public void setReversedEncoder(boolean reversed){
        this.reversed_encoder = reversed;
    }
    public int getCurrentPosition() {
        if(alternate){
            return alternateEncoder.getCurrentPosition();
        }
        return pid_motor.getCurrentPosition();
    }
    public void setAbsPower(double power){
        pid_motor.setPower(power);

    }
    public void move_async_pid(int target){
        target = Math.min(target, maxHardstop);
        target = Math.max(target, minHardstop);
        if(targetPos != target){
            useMotionProfile = false;
            reached = false;
            integralSum = 0;
            if(MAX_DECEL == -1){
                motion_profile_exit_time =  Control.motionProfileTime(MAX_ACCEL, MAX_VEL, distance);
            }else{
                motion_profile_exit_time = Control.motionProfileTime(MAX_VEL, MAX_ACCEL, MAX_DECEL, distance);
            }
            time_stop = timer.seconds();
            time_started = timer.seconds();
            startPos = getCurrentPosition();
            distance = target - getCurrentPosition();

        }
        telemetry.addData(name + "'s Distance", distance);
        telemetry.addData(name + "'s Target", target);
        targetPos = target;
    }

    public void move_async(int target) {
        target = Math.min(target, maxHardstop);
        target = Math.max(target, minHardstop);
        if(targetPos != target){
            if(Math.abs(targetPos - target) < 50){
                useMotionProfile = false;
            }else{
                useMotionProfile = true;
                integralSum = 0;//potentially remove this
            }
            reached = false;
//              integralSum = 0;
            if(MAX_DECEL == -1){
                motion_profile_exit_time =  Control.motionProfileTime(MAX_ACCEL, MAX_VEL, distance);
            }else{
                motion_profile_exit_time = Control.motionProfileTime(MAX_VEL, MAX_ACCEL, MAX_DECEL, distance);
            }
            time_stop = timer.seconds();
            time_started = timer.seconds();
            startPos = getCurrentPosition();
            distance = target - getCurrentPosition();

        }
        telemetry.addData(name + "'s Distance", distance);
        telemetry.addData(name + "'s Target", target);
        targetPos = target;

    }

    public void move_sync(int target_position){
        move_async(target_position);
        while (isBusy()){
            update();
        }
        return;
    }
    public void move_sync(int target_position, BulkRead bulkRead){
        move_async(target_position);
        while (isBusy()){
            bulkRead.clearCache();
            update();
        }
        return;
    }
    public double getPower(){
        return pid_motor.getPower();
    }

    public void update() {
        //temporarily disabled because is bad
//        if(waiting_for_manual && timer.time() - manual_power_time > 0.1){
//            waiting_for_manual = false;o
//            manual = false;
//            move_async(pid_motor.getCurrentPosition());
//            targetPos = pid_motor.getCurrentPosition();
//        }
        if(manual){
            return;
        }
        if(!on){
            return;
        }
//        telemetry.addData(name + " P", P);
//        telemetry.addData(name + " I",I);
//        telemetry.addData(name + " D", D);
//        telemetry.addData(name + " F", F);
        // Obtain the encoder position and calculate the error

        if(useMotionProfile && motionProfileOverride){
            double motion_profile_target_pos;
            double motion_profile_velocity;
            if(MAX_DECEL == -1){
                motion_profile_target_pos = Control.motionProfile(MAX_ACCEL, MAX_VEL, distance, timer.seconds() - time_started) + startPos;
                motion_profile_velocity = Control.motionProfileVelo(MAX_ACCEL, MAX_VEL, distance, timer.seconds() - time_started);
                error =  motion_profile_target_pos - getCurrentPosition();
            }else{
                 motion_profile_target_pos = Control.motionProfile( MAX_VEL, MAX_ACCEL, MAX_DECEL, distance, timer.seconds() - time_started) + startPos;
                motion_profile_velocity = Control.motionProfileVelo( MAX_VEL, MAX_ACCEL, MAX_DECEL, distance, timer.seconds() - time_started);
                error =  motion_profile_target_pos - getCurrentPosition();
            }
            telemetry.addData(name + "'s Motion Profile Target Pos", motion_profile_target_pos);
            telemetry.addData(name + "'s Motion Profile Velocity", motion_profile_velocity);
        }else {
            error = targetPos - getCurrentPosition();
        }

// Calculate time passed
        time_passed = timer.seconds() - time_stop;
          // Update time_stop early

// Proportional term
        out = P * error;

// Integral term with windup protection
        integralSum += error * time_passed;
        if (I * integralSum <= max_integral_component){
            out += I * integralSum;
        } else {
            out += max_integral_component;
        }

// Derivative term, ensuring time_passed is not zero
        if(time_passed > 0) {
            double derivative = (error - lastError) / time_passed;
            out += D * derivative;
        }
// Feedforward term
        out += F;
        out += compensation_power;
// Check if the target has been reached (based on an error threshold)
        boolean new_reached = exit_with_time ? (timer.seconds() - time_started > motion_profile_exit_time) : Math.abs(getCurrentPosition() - targetPos) < reached_range && Math.abs(out) < 0.3;
        if(new_reached && !reached){
            reached = true;
            completed_time = timer.seconds();
        }
        if (power_damp){
            double new_power = out * power_damp_coefficient + previous_power * (1 - power_damp_coefficient);
            setPower(new_power);
            previous_power = out;

        }else {
// Set motor power output
            setPower(out);
        }
// Update lastError for the next iteration
        lastError = error;
        time_stop = timer.seconds();
    }




//    public double getBatteryVoltage() {
//        double result = Double.POSITIVE_INFINITY;
//        for (VoltageSensor sensor : hardware.voltageSensor) {
//            double voltage = sensor.getVoltage();
//            if (voltage > 0) {
//                result = Math.min(result, voltage);
//            }
//        }
//        return result;
//    }
}