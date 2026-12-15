package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;
import org.firstinspires.ftc.teamcode.DECODERobotConstants;
import org.firstinspires.ftc.teamcode.library.FlywheelShotControl;
import org.firstinspires.ftc.teamcode.library.NGCRServo;
import org.firstinspires.ftc.teamcode.library.NGMotor;
import org.firstinspires.ftc.teamcode.library.NGMotorFlywheelTuner;
import org.firstinspires.ftc.teamcode.library.NGServo;
import org.firstinspires.ftc.teamcode.opmodes.BiobuzzTurretTeleOp;

@Config
public class Intake2_0 {
    HardwareMap hardwareMap;
    Telemetry telemetry;
    ElapsedTime timer;
    public NGMotor rollers;
    public static NGMotor flywheels;
    /** Null when "nectarFlywheel" is not in the configuration, so a missing motor cannot crash an auto. */
    public static NGMotor nectarFlywheel;
    /** Null when neither flower ramp servo (flowerRampLeft / flowerRampRight) is configured; collectFromFlower() then just runs the rollers. */
    public FlowerRamp flowerRamp;

    // Flywheel PIDF, kLoad/kRamp: all read from BiobuzzRobotConstants, shared with both teleops.

    /**
     * True for exactly as long as artifacts are being pushed into the POLLEN flywheel. Set and
     * cleared by transferUsingRollersForTime(), read every loop by updateFlywheelPID().
     *
     * Kept as an explicit flag rather than read back from the motor, so the boost lines up exactly
     * with the transfer window in transferUsingRollersForTime().
     */
    private volatile boolean feedingPollen = false;
    /** Same for nectar. Nothing in auto feeds nectar yet, so nothing sets it. */
    private volatile boolean feedingNectar = false;
    public static Servo hoodAdjuster;
    public NGMotor transferRollers;
    public NGServo gate;
    public NGCRServo flicker;
    public NGMotor interTransfer;
    public boolean autoFinished = false;

    /**
     * The gate in front of the POLLEN flywheel. Looked up as "pollenGate" first, then the legacy
     * single "gate", and left null if neither is configured, so a missing gate never stops an auto.
     */
    public double gateOpenPos = BiobuzzRobotConstants.pollenGateOpenPos;

    /**
     * The POLLEN turret. Every auto zeroes it at INIT (turret facing FORWARD) and updateFlywheelPID()
     * holds it at {@link #turretHoldDeg} (0 = forward: the shooter faces the front, as the forward
     * autos assume) every loop after START, unless an auto aims it itself ({@link #turretAimedByAuto}).
     */
    public Turret turret;
    public double turretHoldDeg = 0.0;
    public boolean turretAimedByAuto = false;
    public double gateClosedPos = BiobuzzRobotConstants.pollenGateClosedPos;

    public Intake2_0(HardwareMap hardwareMap, Telemetry telemetry){
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        timer = new ElapsedTime();
        rollers = new NGMotor(hardwareMap, telemetry, BiobuzzRobotConstants.rollers);
        rollers.setDirection(BiobuzzRobotConstants.intakeReversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheels = new NGMotor(hardwareMap, telemetry, BiobuzzRobotConstants.pollenFlywheel);
        gate = findGate(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, telemetry, true);
        Turret.markAutoZero();
        closeGate();   // hold the preload until the first shot opens it
        //flicker = new NGCRServo(hardwareMap, telemetry, BiobuzzRobotConstants.flicker);
        transferRollers = new NGMotor(hardwareMap, telemetry, BiobuzzRobotConstants.transferRollers);
        //interTransfer = new NGMotor(hardwareMap, telemetry, BiobuzzRobotConstants.interTransfer);
        //interTransfer.setDirection(DcMotor.Direction.FORWARD);
        transferRollers.setDirection(BiobuzzRobotConstants.transferReversed
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        DcMotorEx transferEx = null;
        try {
            transferEx = hardwareMap.get(DcMotorEx.class, BiobuzzRobotConstants.transferRollers);
        } catch (Exception ignored) {
        }
        jamGuard = new TransferJamGuard(transferEx);
        NGMotor.kLoad = BiobuzzRobotConstants.flywheelKLoad;
        NGMotor.kRamp = BiobuzzRobotConstants.flywheelKRamp;
        flywheels.init();
        flywheels.setZeroPowerBehavior_Brake();
        flywheels.setDirection(BiobuzzRobotConstants.pollenFlywheelReversed
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        pinFlywheelGains(flywheels, true);
        // Full power from rest until the wheel is about to reach target (FlywheelSpinUp), so the
        // wheel started at START is at speed as early as possible.
        flywheels.setSpinUpMode(BiobuzzTurretTeleOp.SPIN_UP_MODE);
        // Same control law as BiobuzzTurretTeleOp (FlywheelShotControl), re-read every loop.
        flywheels.setShotControl(BiobuzzTurretTeleOp.SHOT_CONTROL_ENABLED);

        try {
            nectarFlywheel = new NGMotor(hardwareMap, telemetry, BiobuzzRobotConstants.nectarFlywheel);
            nectarFlywheel.init();
            nectarFlywheel.setZeroPowerBehavior_Brake();
            nectarFlywheel.setDirection(BiobuzzRobotConstants.nectarFlywheelReversed
                    ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            pinFlywheelGains(nectarFlywheel, false);
        } catch (Exception e) {
            nectarFlywheel = null;
            telemetry.addLine("NECTAR FLYWHEEL NOT CONFIGURED - nectar shooting disabled");
        }

        try {
            flowerRamp = new FlowerRamp(hardwareMap);
            flowerRamp.setPosition(BiobuzzRobotConstants.flowerRampStowedPos);
        } catch (Exception e) {
            flowerRamp = null;
            telemetry.addLine("FLOWER RAMP NOT CONFIGURED - flower intake runs rollers only");
        }
        //hoodAdjuster = hardwareMap.get(Servo.class, DECODERobotConstants.hoodAdjuster);
    }
    public Intake2_0(HardwareMap hardwareMap, Telemetry telemetry, ElapsedTime timer) {
        this(hardwareMap, telemetry);
        this.timer = timer;
    }

    public void setAutoFinished(){
        autoFinished = true;
    }
    public boolean isAutoFinished(){
        return autoFinished;
    }

    public Action setFinished() { return new InstantAction(() -> setAutoFinished()); }

    public Action isFinished() { return new InstantAction(() -> isAutoFinished());}

    public void runRollers(double power){
        rollers.setPower(power);
        //interTransfer.setPower(power);
    }
    public void stopRollers(){
        rollers.setPower(0);
        //interTransfer.setPower(0);
    }
    private NGServo findGate(HardwareMap hardwareMap, Telemetry telemetry) {
        try {
            return new NGServo(hardwareMap, telemetry, BiobuzzRobotConstants.pollenGate);
        } catch (Exception ignored) {
        }
        try {
            NGServo legacy = new NGServo(hardwareMap, telemetry, BiobuzzRobotConstants.gate);
            gateOpenPos = BiobuzzRobotConstants.gateOpenPos;
            gateClosedPos = BiobuzzRobotConstants.gateClosedPos;
            return legacy;
        } catch (Exception ignored) {
        }
        telemetry.addLine("NO GATE CONFIGURED - transfers run without one");
        return null;
    }
    public void openGate(){
        if (gate != null) gate.setPosition(gateOpenPos);
    }
    public void closeGate(){
        if (gate != null) gate.setPosition(gateClosedPos);
    }
    /** The gains setCustomVelocityPID cannot carry - see the PIDF block above. */
    private static void pinFlywheelGains(NGMotor m, boolean pollen) {
        NGMotorFlywheelTuner.setStableKp(m, pollen ? BiobuzzRobotConstants.pollenKpStable : BiobuzzRobotConstants.nectarKpStable);
        NGMotorFlywheelTuner.setRecoveryKp(m, pollen ? BiobuzzRobotConstants.pollenKpRecovery : BiobuzzRobotConstants.nectarKpRecovery);
        NGMotorFlywheelTuner.setAlpha(m, pollen ? BiobuzzRobotConstants.pollenAlpha : BiobuzzRobotConstants.nectarAlpha);
        NGMotorFlywheelTuner.setRecoveryThreshold(m, pollen ? BiobuzzRobotConstants.pollenRecoveryThreshold : BiobuzzRobotConstants.nectarRecoveryThreshold);
    }
    private static void setPollenVelocity(double vel){
        flywheels.setCustomVelocityPID(vel, BiobuzzRobotConstants.pollenKpStable, BiobuzzRobotConstants.pollenKI, BiobuzzRobotConstants.pollenKD, BiobuzzRobotConstants.pollenKF);
    }
    private static void setNectarVelocity(double vel){
        if (nectarFlywheel == null) return;
        nectarFlywheel.setCustomVelocityPID(vel, BiobuzzRobotConstants.nectarKpStable, BiobuzzRobotConstants.nectarKI, BiobuzzRobotConstants.nectarKD, BiobuzzRobotConstants.nectarKF);
    }
    public void runFlywheels(double vel){
        setPollenVelocity(vel);
    }
    public void stopFlywheels(){
        setPollenVelocity(0);
    }
    public void runNectarFlywheel(double vel){
        setNectarVelocity(vel);
    }
    public void stopNectarFlywheel(){
        setNectarVelocity(0);
    }
    public static void initFlywheels(){
        setPollenVelocity(0);
        setNectarVelocity(0);
    }
    public void runTransferRollers(double power){
        unjamming = false;
        setTransferPower(power);
    }
    private void setTransferPower(double power){
        transferRollers.setPower(power);
        if (interTransfer != null) interTransfer.setPower(power);
    }
    public void stopTransferRollers(){
        unjamming = false;
        transferRollers.setPower(0);
        if (interTransfer != null) interTransfer.setPower(0);
    }
    public void hoodAdjusterToPos(double position){
        hoodAdjuster.setPosition(position);
    }
    public void updateVelocity(){
        if(DECODERobotConstants.flywheelsActive) {
            flywheels.updateFlywheels(transferRollers.getPower() > 0);
        }
    }
    /*public Action updateFlywheelPID(){
        return new InstantAction(() -> updateVelocity());
    }*/

    public class updateAction implements Action{

        @Override
        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            // The flag must stay true for the whole transfer and be read every loop: NGMotor starts
            // the ramp timer on the first loop it sees true and resets it when it goes false, so the
            // boost ramps up across the entire transfer and drops back to zero right after.
            // The transfer also runs slowly while intaking (TRANSFER_INTAKE_POWER, collectToGate /
            // collectFromFlower); that must not trigger the load boost, so only a real feed counts.
            flywheels.setShotControl(BiobuzzTurretTeleOp.SHOT_CONTROL_ENABLED);
            flywheels.setSpinUpMode(BiobuzzTurretTeleOp.SPIN_UP_MODE);
            flywheels.updateFlywheels(feedingPollen
                    || (!intakingToGate && transferRollers.getPower() > 0.1));
            updatePollenReady();
            updateJamGuard();
            if (unjamming && unjamTimer.milliseconds() >= BiobuzzTurretTeleOp.TRANSFER_RELEASE_REVERSE_MS) {
                stopTransferRollers();
            }
            if (nectarFlywheel != null) nectarFlywheel.updateFlywheels(feedingNectar);
            if (!turretAimedByAuto) turret.hold(turretHoldDeg);

            telemetry.addData("FW Current Vel", "%.1f", flywheels.getVelocity());
            if (flywheels.isSpinningUp()) telemetry.addLine("FW spinning up (full power)");
            telemetry.addData("FW ready", pollenReadyToShoot());
            if (transferJammed) telemetry.addData("Transfer", "JAMMED - off at %.2f A (intake keeps running)", jamGuard.getTripAmps());
            if (nectarFlywheel != null) {
                telemetry.addData("Nectar FW Current Vel", "%.1f", nectarFlywheel.getVelocity());
            }

            return true;
        }
    }
    public Action updateFlywheelPID(){
        return new updateAction();
    }

    public static void initHood(){
        hoodAdjuster.setPosition(0.9);
    }

    /*public void updateFlywheels(){
        flywheels.update();
    }*/
    public void prepShooter(double power){
        //hoodAdjuster.setPosition(0.5);
        flywheels.setPower(power);
        telemetry.addLine("Ready To Shoot");
        telemetry.addData("Flywheel Velocity: ", flywheels.getVelocity());
        telemetry.update();
    }
    public void shoot(){
        transferArtifacts();
        telemetry.update();
    }
    public void transferArtifacts(){
        rollers.setPower(1);
        transferRollers.setPower(1);
        telemetry.update();
    }
    public void resetOuttake(){
        rollers.setPower(0);
        transferRollers.setPower(0);
        flywheels.setPower(0);
        telemetry.clear();
        telemetry.addLine("Reset Complete");
        telemetry.update();
    }
    public Action runShooter(double vel, double time){
        return new SequentialAction(
                new InstantAction(() -> runFlywheels(vel)),
                new SleepAction(time),
                new InstantAction(() -> stopFlywheels())
        );
    }
    /** Spins BOTH flywheels for {@code time} seconds, then stops both. Used by the BIOBUZZ autos. */
    public Action runShooter(double pollenVel, double nectarVel, double time){
        return new SequentialAction(
                new InstantAction(() -> runFlywheels(pollenVel)),
                new InstantAction(() -> runNectarFlywheel(nectarVel)),
                new SleepAction(time),
                new InstantAction(() -> stopFlywheels()),
                new InstantAction(() -> stopNectarFlywheel())
        );
    }
    public Action stopShooter(){
        return new SequentialAction(
                new InstantAction(() -> stopFlywheels())
        );
    }
    public Action shoot(double time, double vel){
        return new SequentialAction(
                new InstantAction(() -> runFlywheels(vel)),
                new SleepAction(time),
                new InstantAction(() -> stopFlywheels())
        );
    }
    /**
     * BIOBUZZ intake: rollers in AND the transfer at TRANSFER_INTAKE_POWER, carrying artifacts up to
     * the closed gate, for {@code time} seconds - what BiobuzzPollenTeleOp does with the intake on.
     */
    public Action collectToGate(double time) {
        return new SequentialAction(
                new InstantAction(this::endFlowerIntakeKeepRunning),
                new InstantAction(this::startIntakeToGate),
                new SleepAction(time),
                new InstantAction(this::stopIntakeToGate)
        );
    }

    /**
     * Intake on, as BiobuzzTurretTeleOp with A: rollers at intakePower and the transfer at
     * TRANSFER_INTAKE_POWER carrying pollen up to the closed gate. Starting an intake clears an
     * earlier transfer jam (as A does in the teleop).
     */
    private void startIntakeToGate() {
        intakingToGate = true;
        transferJammed = false;
        jamGuard.reset();
        runRollers(BiobuzzRobotConstants.intakePower);
        runTransferRollers(BiobuzzRobotConstants.TRANSFER_INTAKE_POWER);
    }

    private void stopIntakeToGate() {
        if (!feedingPollen) {
            stopRollers();
            stopTransferRollers();
        }
        intakingToGate = false;
        jamGuard.reset();
    }

    // ---- BiobuzzTurretTeleOp's TRANSFER JAM GUARD (same switches and TransferJamGuard thresholds) ----
    private final TransferJamGuard jamGuard;
    /** Transfer switched off by the jam guard while intaking; cleared by the next intake or volley. */
    private boolean transferJammed = false;

    /**
     * Every loop: while an intake runs the transfer at intake speed, a current at or above
     * TransferJamGuard.JAM_CURRENT_AMPS for JAM_CONFIRM_MS stops the TRANSFER (pollen pressed against
     * the closed gate) and the intake rollers keep running to collect the rest - unless
     * BiobuzzTurretTeleOp.TRANSFER_JAM_STOPS_INTAKE. Exactly the teleop's rule.
     */
    private void updateJamGuard() {
        if (!BiobuzzTurretTeleOp.TRANSFER_JAM_GUARD_ENABLED) transferJammed = false;
        boolean watching = BiobuzzTurretTeleOp.TRANSFER_JAM_GUARD_ENABLED && intakingToGate && !transferJammed
                && !feedingPollen && !unjamming && transferRollers.getPower() > 0.0;
        if (jamGuard.update(watching)) {
            transferJammed = true;
            setTransferPower(0.0);
            if (BiobuzzTurretTeleOp.TRANSFER_JAM_STOPS_INTAKE) stopRollers();
        }
    }

    public boolean isTransferJammed() {
        return transferJammed;
    }

    // ---- FLOWER intake: runs on past the FLOWER until the next shooting position ------------------
    // (No intake jam guard here for now; the TRANSFER jam guard above still runs while intaking.)
    /** A FLOWER intake is still running (collectFromFlower started it; endFlowerIntake ends it). */
    private boolean flowerIntakeActive = false;

    /** HiveAutoKit.leaveFlower: the robot is clear of the FLOWER. The ramp stays down while the intake runs. */
    public void setRampClearOfFlower() {
    }

    /**
     * The robot reached the next shooting position after a FLOWER: intake off and the ramp up.
     * Does nothing if no FLOWER intake is running.
     */
    public void endFlowerIntake() {
        if (!flowerIntakeActive) return;
        stopIntakeToGate();
        setFlowerRamp(BiobuzzRobotConstants.flowerRampStowedPos);
        flowerIntakeActive = false;
    }

    /**
     * A turret auto shoots while still seated at the FLOWER: intake off but the ramp STAYS DOWN, so it
     * does not swing up into the FLOWER. HiveAutoKit.leaveFlower raises it once the robot has backed
     * flowerRampClearIn away.
     */
    public void endFlowerIntakeKeepRamp() {
        if (!flowerIntakeActive) return;
        stopIntakeToGate();
        flowerIntakeActive = false;
    }

    /** A new (wall) intake takes over from a FLOWER intake: ramp up, the rollers carry on. */
    private void endFlowerIntakeKeepRunning() {
        if (!flowerIntakeActive) return;
        setFlowerRamp(BiobuzzRobotConstants.flowerRampStowedPos);
        flowerIntakeActive = false;
    }

    /** A FLOWER intake is still running in. */
    public boolean isFlowerIntakeRunning() {
        return flowerIntakeActive;
    }

    public Action endFlowerIntakeAction() {
        return new InstantAction(this::endFlowerIntake);
    }

    /** True while the transfer is only carrying artifacts up to the closed gate (not feeding a shot). */
    private boolean intakingToGate = false;

    /**
     * Waits until the pollen flywheel is within flywheelAtSpeedTolerance of its target, or
     * {@code maxS} seconds, whichever comes first. For the first shot of an auto, which would
     * otherwise feed a wheel still spinning up from rest.
     */
    /** The POLLEN flywheel is spinning and within flywheelAtSpeedTolerance of its target. */
    public boolean pollenAtSpeed() {
        double target = flywheels.targetVelocity;
        return target > 0 && Math.abs(target - flywheels.getVelocity()) <= BiobuzzRobotConstants.flywheelAtSpeedTolerance;
    }

    // ---- BiobuzzTurretTeleOp's ready check (Shooter.updateStrictReady), updated every loop -------
    private final ElapsedTime strictBandTimer = new ElapsedTime(), looseBandTimer = new ElapsedTime();
    private boolean pollenStrictReady = false;

    /** As BiobuzzTurretTeleOp: FILTERED speed inside READY_TOLERANCE_TPS for READY_SETTLE_MS (or within the 50 tps band for READY_FALLBACK_MS). */
    private void updatePollenReady() {
        double target = flywheels.targetVelocity;
        double err = Math.abs(target - NGMotorFlywheelTuner.getSmoothedVelocity(flywheels));
        if (target <= 0 || err > FlywheelShotControl.READY_TOLERANCE_TPS) strictBandTimer.reset();
        if (!pollenAtSpeed()) looseBandTimer.reset();
        pollenStrictReady = target > 0
                && (strictBandTimer.milliseconds() >= FlywheelShotControl.READY_SETTLE_MS
                || looseBandTimer.milliseconds() >= FlywheelShotControl.READY_FALLBACK_MS);
    }

    /** The teleop's condition for opening the gate / starting the feed. */
    public boolean pollenReadyToShoot() {
        return FlywheelShotControl.STRICT_READY ? pollenStrictReady : pollenAtSpeed();
    }

    // ---- transfer reverse after the gate closes (BiobuzzTurretTeleOp TRANSFER_REVERSE_ON_RELEASE) --
    private boolean unjamming = false;
    private final ElapsedTime unjamTimer = new ElapsedTime();

    public Action waitForPollenSpeed(double maxS) {
        return new Action() {
            private long start = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (start < 0) start = System.nanoTime();
                double target = flywheels.targetVelocity;
                boolean atSpeed = target > 0
                        && Math.abs(target - flywheels.getVelocity()) <= BiobuzzRobotConstants.flywheelAtSpeedTolerance;
                return !atSpeed && (System.nanoTime() - start) / 1e9 < maxS;
            }
        };
    }

    /**
     * One BIOBUZZ volley, shot exactly as BiobuzzTurretTeleOp shoots with RT held:
     *   1. gate stays closed until the wheel is READY (pollenReadyToShoot: strict band, as the teleop),
     *      then (TRANSFER_REVERSE_BEFORE_OPEN) the transfer runs backwards for TRANSFER_PRE_OPEN_REVERSE_MS
     *      with the gate still closed, pulling the pollen off it,
     *   2. gate opens; the feed starts once it has swung clear (BiobuzzRobotConstants.gateTravelS)
     *      AND the wheel is still ready - then it is latched for the rest of the volley,
     *   3. transfer at TRANSFER_FEED_POWER (+ intake at transferPower if transferAlsoRunsIntake),
     *      with FEED_METERING pauses when it is on, for {@code time} seconds,
     *   4. gate closes, intake stops, and the transfer reverses for TRANSFER_RELEASE_REVERSE_MS
     *      (TRANSFER_REVERSE_ON_RELEASE) in the background so nothing jams under the gate.
     * Steps 1-2 never wait more than shotReadyMaxWaitS in total (an auto must not hang on a slow
     * wheel). Total: ready wait + pre-open reverse + gate time + time.
     */
    public Action feedPollen(double time) {
        return new Action() {
            private int stage = 0;
            private final ElapsedTime waitTimer = new ElapsedTime(), gateTimer = new ElapsedTime(),
                    feedTimer = new ElapsedTime(), meterTimer = new ElapsedTime();
            private boolean meterPaused = false;
            private boolean preOpened = false;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                boolean timedOut = stage > 0 && waitTimer.seconds() >= BiobuzzRobotConstants.shotReadyMaxWaitS;
                if (stage == 0) {
                    endFlowerIntake();
                    intakingToGate = false;
                    transferJammed = false;
                    jamGuard.reset();
                    preOpened = gatePreOpened;
                    gatePreOpened = false;
                    if (!preOpened) closeGate();
                    runTransferRollers(0);
                    waitTimer.reset();
                    stage = 1;
                    timedOut = false;
                }
                if (stage == 1) {
                    if (!pollenReadyToShoot() && !timedOut) return true;
                    if (preOpened) {
                        feedingPollen = true;
                        meterPaused = false;
                        feedTimer.reset();
                        stage = 3;
                    } else if (BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN && BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS > 0) {
                        setTransferPower(-BiobuzzTurretTeleOp.TRANSFER_RELEASE_REVERSE_POWER);
                        gateTimer.reset();
                        stage = 4;
                    } else {
                        openGate();
                        gateTimer.reset();
                        stage = 2;
                    }
                }
                if (stage == 4) {
                    if (gateTimer.milliseconds() < BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS) return true;
                    runTransferRollers(0);
                    openGate();
                    gateTimer.reset();
                    stage = 2;
                }
                if (stage == 2) {
                    boolean clear = gateTimer.seconds() >= BiobuzzRobotConstants.gateTravelS(gateClosedPos, gateOpenPos);
                    if (!clear || (!pollenReadyToShoot() && !timedOut)) return true;
                    feedingPollen = true;
                    meterPaused = false;
                    feedTimer.reset();
                    stage = 3;
                }
                if (feedTimer.seconds() < time) {
                    meter();
                    runTransferRollers(meterPaused ? FlywheelShotControl.FEED_PAUSE_POWER
                            : BiobuzzRobotConstants.TRANSFER_FEED_POWER);
                    if (BiobuzzRobotConstants.transferAlsoRunsIntake) {
                        runRollers(meterPaused ? 0.0 : BiobuzzRobotConstants.transferPower);
                    }
                    return true;
                }
                closeGate();
                stopRollers();
                feedingPollen = false;
                if (BiobuzzTurretTeleOp.TRANSFER_REVERSE_ON_RELEASE) {
                    setTransferPower(-BiobuzzTurretTeleOp.TRANSFER_RELEASE_REVERSE_POWER);
                    unjamming = true;
                    unjamTimer.reset();
                } else {
                    stopTransferRollers();
                }
                return false;
            }

            /** BiobuzzTurretTeleOp's Shooter.meterPause. */
            private void meter() {
                if (!FlywheelShotControl.FEED_METERING) {
                    meterPaused = false;
                    return;
                }
                double deficit = flywheels.targetVelocity - NGMotorFlywheelTuner.getSmoothedVelocity(flywheels);
                if (!meterPaused && deficit > FlywheelShotControl.FEED_PAUSE_DROP_TPS) {
                    meterPaused = true;
                    meterTimer.reset();
                } else if (meterPaused && (deficit <= FlywheelShotControl.FEED_RESUME_TPS
                        || meterTimer.seconds() >= FlywheelShotControl.FEED_PAUSE_MAX_S)) {
                    meterPaused = false;
                }
            }
        };
    }

    /** The gate was opened ahead of the shot by {@link #preOpenGate} and nothing has fed through it yet. */
    private boolean gatePreOpened = false;

    /** Seconds {@link #preOpenGate} takes: the pre-open transfer reverse, then the gate swing. */
    public double gateOpenS() {
        double reverse = BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN
                ? BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS / 1000.0 : 0.0;
        return reverse + BiobuzzRobotConstants.gateTravelS(gateClosedPos, gateOpenPos);
    }

    /**
     * Opens the pollen gate ahead of a shot, so it is already open when the robot reaches the shooting
     * position: the intake (wall or FLOWER, the ramp stays where it is) and the transfer stop, the
     * transfer runs backwards for TRANSFER_PRE_OPEN_REVERSE_MS with the gate still closed, then the gate
     * opens and this ends once it has swung clear. Nothing drives the pollen while the gate stands
     * open; the next {@link #feedPollen} or {@link #feedUntil} starts feeding without its own reverse
     * and gate wait. Takes {@link #gateOpenS}.
     */
    public Action preOpenGate() {
        return new Action() {
            private int stage = 0;
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (stage == 0) {
                    flowerIntakeActive = false;
                    stopIntakeToGate();
                    transferJammed = false;
                    gatePreOpened = false;
                    closeGate();
                    if (BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN && BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS > 0) {
                        runTransferRollers(-BiobuzzTurretTeleOp.TRANSFER_RELEASE_REVERSE_POWER);
                    }
                    timer.reset();
                    stage = 1;
                }
                if (stage == 1) {
                    double reverseS = BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN
                            ? BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS / 1000.0 : 0.0;
                    if (timer.seconds() < reverseS) return true;
                    runTransferRollers(0);
                    openGate();
                    timer.reset();
                    stage = 2;
                }
                if (timer.seconds() < BiobuzzRobotConstants.gateTravelS(gateClosedPos, gateOpenPos)) return true;
                gatePreOpened = true;
                return false;
            }
        };
    }

    /**
     * Shoots continuously until {@code done} returns true: gate open (opened here first, as
     * {@link #feedPollen} does, unless {@link #preOpenGate} already did), transfer at TRANSFER_FEED_POWER
     * with FEED_METERING pauses, and the intake rollers running the whole time, so pollen picked up
     * meanwhile (a FLOWER with the ramp down) goes straight through to the flywheel. Then the gate
     * closes, the rollers stop and the transfer reverses as after a volley. The flower ramp is not
     * touched. Wait for the wheel and the aim before starting it.
     */
    public Action feedUntil(BooleanSupplier done) {
        return new Action() {
            private int stage = 0;
            private final ElapsedTime timer = new ElapsedTime(), meterTimer = new ElapsedTime();
            private boolean meterPaused = false;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (stage == 0) {
                    flowerIntakeActive = false;
                    intakingToGate = false;
                    transferJammed = false;
                    jamGuard.reset();
                    boolean preOpened = gatePreOpened;
                    gatePreOpened = false;
                    if (preOpened) {
                        stage = 2;
                    } else {
                        closeGate();
                        runTransferRollers(BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN
                                ? -BiobuzzTurretTeleOp.TRANSFER_RELEASE_REVERSE_POWER : 0);
                        timer.reset();
                        stage = 1;
                    }
                }
                if (stage == 1) {
                    double reverseS = BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN
                            ? BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS / 1000.0 : 0.0;
                    if (timer.seconds() < reverseS) return true;
                    runTransferRollers(0);
                    openGate();
                    timer.reset();
                    stage = 4;
                }
                if (stage == 4) {
                    if (timer.seconds() < BiobuzzRobotConstants.gateTravelS(gateClosedPos, gateOpenPos)) return true;
                    stage = 2;
                }
                if (stage == 2) {
                    feedingPollen = true;
                    meterPaused = false;
                    stage = 3;
                }
                if (!done.getAsBoolean()) {
                    meter();
                    runTransferRollers(meterPaused ? FlywheelShotControl.FEED_PAUSE_POWER
                            : BiobuzzRobotConstants.TRANSFER_FEED_POWER);
                    runRollers(meterPaused ? BiobuzzRobotConstants.intakePower : BiobuzzRobotConstants.transferPower);
                    return true;
                }
                closeGate();
                stopRollers();
                feedingPollen = false;
                if (BiobuzzTurretTeleOp.TRANSFER_REVERSE_ON_RELEASE) {
                    setTransferPower(-BiobuzzTurretTeleOp.TRANSFER_RELEASE_REVERSE_POWER);
                    unjamming = true;
                    unjamTimer.reset();
                } else {
                    stopTransferRollers();
                }
                return false;
            }

            private void meter() {
                if (!FlywheelShotControl.FEED_METERING) {
                    meterPaused = false;
                    return;
                }
                double deficit = flywheels.targetVelocity - NGMotorFlywheelTuner.getSmoothedVelocity(flywheels);
                if (!meterPaused && deficit > FlywheelShotControl.FEED_PAUSE_DROP_TPS) {
                    meterPaused = true;
                    meterTimer.reset();
                } else if (meterPaused && (deficit <= FlywheelShotControl.FEED_RESUME_TPS
                        || meterTimer.seconds() >= FlywheelShotControl.FEED_PAUSE_MAX_S)) {
                    meterPaused = false;
                }
            }
        };
    }

    /** The pollen flywheel's filtered speed as a fraction of its target (0 when it has no target). */
    public double pollenSpeedFraction() {
        double target = flywheels.targetVelocity;
        return target > 0 ? NGMotorFlywheelTuner.getSmoothedVelocity(flywheels) / target : 0.0;
    }

    public Action collect(double time) {
        return new SequentialAction(
                new InstantAction(() -> runRollers(1)),
                new SleepAction(time),
                new InstantAction(() -> stopRollers())
        );
    }
    /**
     * Intake from a FLOWER: swing the ramp down to the intake position and start the intake, then
     * wait {@code time} seconds at the FLOWER. The intake and ramp are NOT stopped here: they run on
     * until the next shooting position (startFlowerIntake).
     */
    public Action collectFromFlower(double time) {
        return new SequentialAction(
                new InstantAction(this::startFlowerIntake),
                new SleepAction(time)
        );
    }

    /**
     * Ramp down, intake on (rollers + transfer at TRANSFER_INTAKE_POWER, transfer jam guard active),
     * and both STAY that way after the collect time until the robot reaches the next shooting
     * position (endFlowerIntake, from HiveAutoKit.leaveFlower / transfer / beginPark, feedPollen).
     */
    private void startFlowerIntake() {
        setFlowerRamp(BiobuzzRobotConstants.flowerRampIntakePos);
        startIntakeToGate();
        flowerIntakeActive = true;
    }
    /**
     * Swings the flower ramp to its intake position and returns immediately, so it can be placed at
     * the start of the turn toward a FLOWER and deploy while the robot is still turning.
     * collectFromFlower() sets the same position again (harmless).
     */
    public Action deployFlowerRamp() {
        return new InstantAction(() -> setFlowerRamp(BiobuzzRobotConstants.flowerRampIntakePos));
    }
    public Action stowFlowerRamp() {
        return new InstantAction(() -> setFlowerRamp(BiobuzzRobotConstants.flowerRampStowedPos));
    }
    public void setFlowerRamp(double position) {
        if (flowerRamp != null) flowerRamp.setPosition(position);
    }

    /**
     * Stops everything an interrupted action could have left running: rollers, transfer, gate, the
     * load-boost flags and the flower ramp. Used when the park watchdog cuts an auto short.
     */
    public void stopAllFeeding() {
        flowerIntakeActive = false;
        gatePreOpened = false;
        feedingPollen = false;
        intakingToGate = false;
        transferJammed = false;
        feedingNectar = false;
        stopRollers();
        stopTransferRollers();
        closeGate();
        setFlowerRamp(BiobuzzRobotConstants.flowerRampStowedPos);
    }
    public Action preventEscape(double time){
        return new SequentialAction(
                new InstantAction(() -> runRollers(0.3)),
                new SleepAction(time),
                new InstantAction(() -> stopRollers())
        );
    }
    /**
     * One volley into the POLLEN flywheel: gate open, TRANSFER motor on (plus the intake if
     * transferAlsoRunsIntake), for {@code time} seconds, then everything off. Same duration as
     * before the motors were split, so auto timing is unchanged.
     */
    public Action transferUsingRollersForTime(double time, double p){
        return new SequentialAction(
                new InstantAction(() -> openGate()),
                new InstantAction(() -> feedingPollen = true),
                new InstantAction(() -> runTransferRollers(p)),
                new InstantAction(() -> {
                    if (BiobuzzRobotConstants.transferAlsoRunsIntake) runRollers(p);
                }),
                new SleepAction(time),
                new InstantAction(() -> closeGate()),
                new InstantAction(() -> stopTransferRollers()),
                new InstantAction(() -> stopRollers()),
                new InstantAction(() -> feedingPollen = false)
        );
    }
    public Action transferUsingRollers(double p){
        return new ParallelAction(
                new InstantAction(() -> runTransferRollers(p)),
                new InstantAction(() -> runRollers(p))
        );
    }
    public Action disableTransfer(){
        return new ParallelAction(
                new InstantAction(() -> stopTransferRollers()),
                new InstantAction(() -> stopRollers())
        );
    }
    public Action setHoodAdjuster(double pos){
        return new SequentialAction(
                new InstantAction(() -> hoodAdjusterToPos(pos))
        );
    }
}
