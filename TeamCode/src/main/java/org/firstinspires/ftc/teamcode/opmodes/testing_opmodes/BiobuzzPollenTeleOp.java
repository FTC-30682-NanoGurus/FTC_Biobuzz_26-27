package org.firstinspires.ftc.teamcode.opmodes.testing_opmodes;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.AllianceSelector;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveAligner;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.LaunchVelocityTable;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.MecaTank;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.Turret;
import org.firstinspires.ftc.teamcode.library.BulkRead;
import org.firstinspires.ftc.teamcode.library.NGMotor;
import org.firstinspires.ftc.teamcode.library.NGMotorFlywheelTuner;
import org.firstinspires.ftc.teamcode.roadrunner.PoseStorage;

/**
 * Turret robot: aims with the CHASSIS while the turret is held facing forward (use
 * BiobuzzTurretTeleOp to aim with the turret). BiobuzzShooterTeleOp with POLLEN shooting only: same drive, intake, flower ramp and pollen
 * shooter controls, no nectar wheel. The left trigger and gamepad 2's X do nothing here.
 *
 * <h2>Shared transfer</h2>
 * The transfer ({@code transferRollers}) is one motor feeding both shooters, so while it runs it
 * also pushes on the nectar side. The nectar gate ({@code BiobuzzRobotConstants.nectarGate}) is
 * therefore held CLOSED for the whole opmode if it is configured, and nectar just spins against it.
 *
 * The pollen gate is the feed interlock: it opens only once the right trigger is held AND the
 * wheel is within {@code BiobuzzRobotConstants.flywheelAtSpeedTolerance} of target, then stays
 * open until the trigger is released. The transfer then stays stopped (even with the intake on)
 * until the gate has had time to reach its open position - see {@link #gateTravelMs()} - and
 * then runs until the trigger is released. While it runs the intake is also driven forward if
 * {@code BiobuzzRobotConstants.transferAlsoRunsIntake}.
 *
 * <h2>Flower ramp</h2>
 * The flower ramp (two servos, FlowerRamp) starts at {@code flowerRampStowedPos}. Right bumper on
 * either pad toggles it between stowed and {@code flowerRampIntakePos}; dropping it to the intake
 * position also switches the intake on if it was off. Stowing it leaves the intake as it was.
 *
 * <h2>CONTROLS - gamepad 1 can do everything alone</h2>
 * <pre>
 * GAMEPAD 1
 *   Left stick .......... drive (field centric)       Right stick X ... turn
 *   LB (hold) precision                               Y field centric   X heading hold
 *   Dpad left ........... translation hold            Back / Options .. re-zero "forward"
 *   A ................... intake + transfer on/off     B (hold) ........ both reverse
 *   RB .................. flower ramp down/up (down also turns the intake on)
 *   Right trigger (hold)  SHOOT POLLEN  (spins up, gate opens once at speed, transfer feeds;
 *                         release closes the gate). With WHEEL_LOCK_ENABLED the robot also holds
 *                         its spot against pushes; with AUTO_ALIGN_ENABLED it turns onto our up
 *                         HIVE CELL and the gate waits for ON TARGET.
 * INIT: B = RED alliance, X = BLUE (either pad) - picks which HIVE tags auto-align uses.
 * gamepad2 BACK (during the match) ... auto-align off / back on. Off, RT shoots without aiming.
 *   Dpad right .......... flywheel on/off (keep it spinning between shots)
 *   Dpad up / down ...... target velocity +/- VELOCITY_STEP (a trim on the table with USE_VELOCITY_TABLE)
 *
 * GAMEPAD 2 (optional)
 *   A / B / RB / right trigger / dpad right / dpad up+down ... same as gamepad 1
 * </pre>
 */
@Config
@TeleOp(name = "BioBuzz Drive + Pollen Shooter Test", group = "testing")
public class BiobuzzPollenTeleOp extends LinearOpMode {

    // =============================================================================================
    // DRIVE - as driveTesting
    // =============================================================================================
    public static double TELEMETRY_INTERVAL_MS = 200.0;

    /** TEMPORARY: no acceleration limits, linear sticks. See MecaTank.setFullSpeed. */
    public static boolean FULL_SPEED = true;

    // Flywheel motor, direction, fixed velocity, PIDF, kLoad/kRamp, at-speed tolerance and the
    // intake/transfer powers all come from BiobuzzRobotConstants - the same values the autos use.

    /** One dpad press, TICKS/SECOND. */
    public static double VELOCITY_STEP = 25.0;
    /**
     * Pollen flywheel velocity from LaunchVelocityTable by the HIVE distance (HiveAligner, so it
     * needs AUTO_ALIGN_ENABLED and a CELL seen once), interpolated between its rows and clamped to
     * its end rows outside them. The target only changes while the gate is closed, so a volley is
     * shot at one speed; the PIDF keeps running and just follows the new target. Dpad up/down
     * trims on top of the table. With no distance yet it falls back to pollenFixedShootingVel.
     * false = the fixed velocity with dpad steps, as before.
     */
    public static boolean USE_VELOCITY_TABLE = false;
    public static double TRIGGER_THRESHOLD = 0.5;
    /**
     * The gate servo has no position feedback, so "at its open position" is timed from its speed:
     * REV Smart Robot Servo, 0.14 s per 60 degrees at 6 V, about 0.17 s on the hub's 5 V servo
     * port. Travel is |open - closed| of its 180-degree range. Plus a margin, MILLISECONDS.
     */
    public static double GATE_SEC_PER_60_DEG = 0.17;
    public static double GATE_RANGE_DEG = 180.0;
    public static double GATE_SETTLE_MARGIN_MS = 40.0;
    /**
     * When RT is released, run the transfer in REVERSE for TRANSFER_RELEASE_REVERSE_MS, timed from
     * the moment the gate is commanded shut, pulling the next artifact back so it cannot jam under
     * the closing gate. false = the transfer just stops on release, as before.
     */
    public static boolean TRANSFER_REVERSE_ON_RELEASE = true;
    public static double TRANSFER_RELEASE_REVERSE_MS = 1400.0;
    public static double TRANSFER_RELEASE_REVERSE_POWER = 1.0;

    /**
     * Flip each motor relative to BiobuzzRobotConstants, for this opmode only (the autos and the
     * other teleops keep the constants as they are). Read once at init.
     */
    public static boolean
        REVERSE_INTAKE = true,
        REVERSE_TRANSFER = false,
        REVERSE_FLYWHEEL = false;

    /**
     * POLLEN counter on the PROXIMITY (distance) reading of the REV Color Sensor V3
     * (BiobuzzRobotConstants.colorSensor) - colour is not used. While the intake runs forward from A,
     * the sensor learns its usual (empty) reading; each time the reading dips POLLEN_DIP_MM or more
     * below that, one POLLEN has entered the robot. When the count reaches POLLEN_FULL_COUNT the
     * intake and transfer switch off once (then the FULL_EJECT_S eject, if set). A turns them back on
     * as usual. A finished shot resets the count to 0.
     * false = the opmode behaves exactly as without it (the sensor is not even read).
     */
    public static boolean POLLEN_COUNTER_ENABLED = true;
    /** Pollen count at which the intake stops. */
    public static int POLLEN_FULL_COUNT = 4;
    /** A reading this far below the usual (empty) reading is a pollen at the sensor, MILLIMETRES. */
    public static double POLLEN_DIP_MM = 10.0;
    /** The dip has to come back above usual - POLLEN_DIP_MM * this before the next pollen can count. */
    public static double POLLEN_RELEASE_FRACTION = 0.5;
    /** How fast the usual (empty) reading follows the sensor while no pollen is there, SECONDS. */
    public static double POLLEN_BASELINE_TAU_S = 0.5;
    /**
     * After FULL switches the intake and transfer off, run the INTAKE (not the transfer) in reverse
     * this long, SECONDS, at intakeReversePower, to spit out pollen beyond what the robot can hold.
     * A, B or a shot ends it early. 0 = no eject.
     */
    public static double FULL_EJECT_S = 1.5;

    /**
     * WHEEL LOCK while the right trigger is held: the robot actively holds the spot (and heading)
     * where the trigger was pressed on odometry, pushing back against defense instead of just
     * braking. Sticks are ignored while it is locked. false = RT only shoots, as before.
     */
    public static boolean WHEEL_LOCK_ENABLED = true;
    /** in/s of push-back per inch the robot is moved off its spot, and the cap. */
    public static double LOCK_KP = 6.5;
    public static double LOCK_MAX_IN_S = 30.0;
    /** Errors below these are left alone, so the wheels do not buzz on sensor LSBs. */
    public static double LOCK_DEADBAND_IN = 0.15;
    public static double LOCK_HEADING_KP = 6.0;
    public static double LOCK_HEADING_DEADBAND_DEG = 0.3;
    public static double LOCK_MAX_TURN_RATE = 4.0;

    /**
     * AUTO-ALIGN while the right trigger is held: turns to aim at OUR alliance's up HIVE CELL
     * (HiveAligner - odometry runs the heading loop, the camera only locates the CELL), and the gate
     * waits for ON TARGET before the first artifact goes. With the wheel lock it aims in place; without
     * it the left stick still translates. Read at INIT (it opens the camera). false = no camera at all.
     */
    public static boolean AUTO_ALIGN_ENABLED = false;

    /**
     * Start from the pose the last auto stored (field coordinates: can aim before seeing a tag).
     * false (or none stored) = BiobuzzRobotConstants.teleopDefaultStart*, corrected by the camera.
     */
    public static boolean USE_AUTO_END_POSE = true;
    /** Translation while aligning without the wheel lock: full-stick in/s, accel in/s^2, turn rad/s. */
    public static double ALIGN_DRIVE_MAX_IN_S = 40.0;
    public static double ALIGN_DRIVE_ACCEL_IN_S2 = 70.0;
    public static double DRIVER_MAX_TURN_RATE = 3.0;

    /**
     * DRIVE WHILE AIMING: while the wheel lock AND auto-align are both active (RT held), the left
     * stick moves the locked spot instead of being ignored, so the robot can be repositioned while
     * it aims - and is still pushed back to that moving spot if another robot shoves it. The stick
     * tops out at AIMING_DRIVE_MAX_IN_S, and artifacts only feed while the robot is actually slower
     * than AIMING_FEED_MAX_IN_S (a shot carries the robot's velocity sideways into the miss).
     * false = exactly the behaviour before it: the lock holds a fixed spot and ignores the sticks.
     */
    public static boolean DRIVE_WHILE_AIMING_ENABLED = false;
    /**
     * Full-stick speed while aiming, in/s. A shot inherits the robot's velocity: at ~0.5 s flight,
     * 8 in/s puts it ~4 in sideways, about half the CELL opening's margin (5 in/s barely overcame
     * the drive's friction). Lower it if moving shots miss; raise it if shots still land.
     */
    public static double AIMING_DRIVE_MAX_IN_S = 14.0; 
    /**
     * The first artifact of a volley waits until the measured speed is below this, in/s (resumes
     * below 80% of it). Once the transfer has started it stays on until RT is released.
     */
    public static double AIMING_FEED_MAX_IN_S = 11.0;
    /**
     * true = also pause the transfer mid-volley whenever the speed goes over AIMING_FEED_MAX_IN_S
     * (the old behaviour - it flickered on and off while driving near the limit).
     */
    public static boolean PAUSE_FEED_WHEN_TOO_FAST = false;
    /** The moving spot never runs more than this ahead of the robot (blocked = no lunge later), in. */
    public static double AIMING_LEASH_IN = 3.0;
    public static double AIMING_DRIVE_ACCEL_IN_S2 = 40.0;

    private HiveAligner aligner;
    private final LaunchVelocityTable velocityTable = new LaunchVelocityTable();
    private double velocityTrim = 0.0;
    private String velocityNote = "fixed";
    private boolean shotHoldActive = false;
    private Pose2d holdPose;
    private double cmdVx = 0, cmdVy = 0, driverForwardRef = 0;
    /** Drive while aiming: the stick's (accel-limited) field velocity, and whether feeding is allowed. */
    private double stickVx = 0, stickVy = 0;
    private boolean slowEnoughToFeed = true;
    private String holdNote = "";

    private MecaTank mecaTank;
    private BulkRead bulkRead;
    private DcMotorEx rollers;
    /** Null when "transferRollers" is not configured - the wheels still spin, nothing feeds. */
    private DcMotorEx transfer;
    private double lastTransferPower = Double.NaN;
    private Shooter pollen;
    /** Turret robot: this opmode aims with the CHASSIS, so the turret is held facing forward (0). */
    private Turret turret;
    /** Held closed all opmode; null when not configured. */
    private Servo nectarGate;

    private boolean intakeOn = false;
    private final PollenCounter counter = new PollenCounter();
    private boolean wasTransferring = false;
    /** Ejecting extra pollen after FULL (see FULL_EJECT_S). */
    private boolean ejecting = false;
    private final ElapsedTime ejectTimer = new ElapsedTime();
    private boolean flywheelOn = false;
    private double lastRollerPower = Double.NaN;
    /** Null when neither flower ramp servo is configured - the toggle then only switches the intake on. */
    private FlowerRamp flowerRamp;
    private boolean flowerRampDown = false;

    private final ElapsedTime telemetryTimer = new ElapsedTime();
    // gamepad1 drive toggles
    private boolean prevY, prevX, prevBack, prevOptions, prevLeft1;
    // shooter / intake edges, per pad
    /** gamepad2 BACK toggles auto-align off/on during the match (starts on). */
    private boolean alignOffByDriver = false, prevBack2 = false;
    private boolean prevA1, prevA2, prevRight1, prevRight2, prevUp1, prevUp2, prevDown1, prevDown2, prevRB1, prevRB2;

    // =============================================================================================
    // The pollen flywheel and its gate - BiobuzzShooterTeleOp's Shooter, pollen gains only.
    // =============================================================================================
    private class Shooter {
        final String label;
        final NGMotor motor;
        String fault = "";

        /** Null when the gate is not in the configuration. Unplugged-but-configured is not null. */
        final Servo gate;
        String gateFault = "";
        boolean gateOpen = false;
        /** Last position written, so an unchanged command costs no hub write. */
        double lastGatePos = Double.NaN;
        final ElapsedTime gateTimer = new ElapsedTime();
        /** Since the gate was last commanded shut after being open; starts far in the past. */
        final ElapsedTime closeTimer = new ElapsedTime(0);
        private boolean everClosedAfterOpen = false;

        /** True for TRANSFER_RELEASE_REVERSE_MS after the gate was commanded shut following a shot. */
        boolean closing() {
            return everClosedAfterOpen && !gateOpen && closeTimer.milliseconds() < TRANSFER_RELEASE_REVERSE_MS;
        }

        double target;
        double velocity = 0.0;
        boolean spinningUp = false;
        /** Gate open, swung clear and wheel reached speed; held until the gate closes. */
        boolean ready = false;
        /** The transfer is actually pushing into this side this loop (drives the kLoad boost). */
        boolean feeding = false;
        boolean powerCut = true;
        /** Set on the spin-up edge so drive() stands down for that one loop. */
        private boolean armedThisLoop = false;

        Shooter(String label, String motorName, String gateName, boolean reversed, double target) {
            this.label = label;
            this.target = target;
            NGMotor m = null;
            try {
                m = new NGMotor(hardwareMap, telemetry, motorName);
                m.init();   // RUN_WITHOUT_ENCODER + BRAKE; getVelocity() still needs the encoder cable
                m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
                // Printed under its own label instead of updateFlywheels()'s fixed keys.
                m.setTelemetryEnabled(false);
            } catch (Exception e) {
                // A missing motor costs that wheel, not the whole opmode.
                m = null;
                fault = "'" + motorName + "' not in the configuration";
            }
            motor = m;
            if (motor != null) applyGains(0.0);

            Servo g = null;
            try {
                g = hardwareMap.get(Servo.class, gateName);
            } catch (Exception e) {
                gateFault = "'" + gateName + "' not in the configuration";
            }
            gate = g;
            setGate(false);
        }


        /** Never opens with no gate configured; with a gate configured but unplugged the write just goes nowhere. */
        void setGate(boolean open) {
            if (gate == null) open = false;
            if (open && !gateOpen) gateTimer.reset();
            if (!open && gateOpen) {   // the gate starts swinging shut now
                closeTimer.reset();
                everClosedAfterOpen = true;
            }
            gateOpen = open;
            if (gate == null) return;
            double pos = open ? BiobuzzRobotConstants.pollenGateOpenPos : BiobuzzRobotConstants.pollenGateClosedPos;
            if (pos != lastGatePos) {
                gate.setPosition(pos);
                lastGatePos = pos;
            }
        }

        /** setCustomVelocityPID resets the integral and the loop timer - only call on spin-up. */
        private void applyGains(double velocityTarget) {
            double kps = BiobuzzRobotConstants.pollenKpStable;
            motor.setCustomVelocityPID(velocityTarget, kps, BiobuzzRobotConstants.pollenKI,
                    BiobuzzRobotConstants.pollenKD, BiobuzzRobotConstants.pollenKF);
            // The gains setCustomVelocityPID cannot carry: NGMotor ignores the P passed to it and
            // schedules between these two instead.
            NGMotorFlywheelTuner.setStableKp(motor, kps);
            NGMotorFlywheelTuner.setRecoveryKp(motor, BiobuzzRobotConstants.pollenKpRecovery);
            NGMotorFlywheelTuner.setAlpha(motor, BiobuzzRobotConstants.pollenAlpha);
            NGMotorFlywheelTuner.setRecoveryThreshold(motor, BiobuzzRobotConstants.pollenRecoveryThreshold);
        }

        /**
         * First half of the loop: spin state and gate. Call drive() once the shared transfer has
         * been decided.
         * @param wantSpin  spin up (toggle or shoot trigger)
         * @param wantFeed  shoot trigger is held
         */
        void update(boolean wantSpin, boolean wantFeed) {
            update(wantSpin, wantFeed, true);
        }

        /** @param aimReady the aim allows the gate to open (always true without auto-align) */
        void update(boolean wantSpin, boolean wantFeed, boolean aimReady) {
            armedThisLoop = false;
            if (motor == null) {
                setGate(false);
                ready = false;
                return;
            }
            velocity = motor.getVelocity();

            // Spin-up edge: re-arm the controller, then stand down for one loop so its first
            // velocity read gets a full loop period of dt (see Biobuzz_TeleOp.ShooterSide).
            if (wantSpin && !spinningUp) {
                applyGains(target);
                spinningUp = true;
                powerCut = false;
                armedThisLoop = true;
                setGate(false);
                ready = false;
                return;
            }
            if (!wantSpin && spinningUp) NGMotorFlywheelTuner.resetVelocityFilter(motor);
            spinningUp = wantSpin;

            // Open once at speed, then hold open for the rest of the trigger press.
            if (!spinningUp || !wantFeed) setGate(false);
            else if (!gateOpen && atSpeed() && aimReady) setGate(true);
            // Latched like the gate: each artifact dips the wheel below tolerance, and dropping
            // ready on that dip is what made the transfer pulse.
            ready = gateOpen && (ready || (gateTimer.milliseconds() >= gateTravelMs() && atSpeed()));
        }

        /** Second half of the loop. @param loading the transfer is pushing into the wheel */
        void drive(boolean loading) {
            feeding = loading;
            if (motor == null || armedThisLoop) return;
            if (spinningUp) {
                // Plain field write: a dpad change must not reset the controller underneath it.
                motor.targetVelocity = target;
                motor.updateFlywheels(feeding);    // feeding drives the kLoad + kRamp boost
            } else {
                motor.targetVelocity = 0.0;
                // Cut power once rather than asking the loop for 0, which would brake the wheel
                // hard against its own momentum.
                if (!powerCut) {
                    motor.setAbsPower(0.0);
                    powerCut = true;
                }
            }
        }

        boolean atSpeed() {
            return spinningUp && target > 0 && Math.abs(target - velocity) <= BiobuzzRobotConstants.flywheelAtSpeedTolerance;
        }

        void stop() {
            setGate(false);
            if (motor == null) return;
            spinningUp = false;
            ready = false;
            feeding = false;
            powerCut = true;
            motor.targetVelocity = 0.0;
            motor.setAbsPower(0.0);
        }

        void telemetry() {
            String name = label;
            if (motor == null) {
                telemetry.addData(name, "MISSING - " + fault);
            } else {
                telemetry.addData(name, "%s   target %.0f / actual %.0f tps   power %.2f",
                        !spinningUp ? "idle" : feeding ? "FEEDING" : gateOpen && !ready ? "gate opening"
                                : atSpeed() ? "AT SPEED" : "spinning up",
                        target, velocity, motor.getPower());
            }
            telemetry.addData("   " + label + " gate", gate == null ? "not configured - skipped ("
                    + gateFault + ")" : (gateOpen ? "OPEN" : "closed") + String.format(" (%.2f)", lastGatePos));
        }
    }

    /** Time for the gate to swing from closed to fully open, MILLISECONDS. */
    static double gateTravelMs() {
        double deg = Math.abs(BiobuzzRobotConstants.pollenGateOpenPos - BiobuzzRobotConstants.pollenGateClosedPos) * GATE_RANGE_DEG;
        return deg / 60.0 * GATE_SEC_PER_60_DEG * 1000.0 + GATE_SETTLE_MARGIN_MS;
    }

    // =============================================================================================
    // POLLEN counter - proximity only: one dip below the usual reading = one POLLEN in
    // =============================================================================================
    private class PollenCounter {
        /** Set when the count reaches POLLEN_FULL_COUNT; the opmode clears it once acted on. */
        boolean justFilled = false;
        /** Null when the sensor is not in the configuration - the counter then does nothing. */
        DistanceSensor sensor;
        String fault = "";
        double distanceMm = Double.NaN;
        /** The usual (empty) reading, learned while no pollen is at the sensor. NaN until the first read. */
        double baselineMm = Double.NaN;
        boolean seeing = false;
        int count = 0;
        private final ElapsedTime loopTimer = new ElapsedTime();

        void init() {
            try {
                sensor = hardwareMap.get(DistanceSensor.class, BiobuzzRobotConstants.colorSensor);
            } catch (Exception e) {
                sensor = null;
                fault = "'" + BiobuzzRobotConstants.colorSensor + "' not in the configuration";
            }
        }

        /**
         * @param counting the intake is running forward from A (not shooting, not reversing). The
         *                 sensor is only read then; the pollen-present state is kept across a pause,
         *                 so a pollen left sitting at the sensor is not counted twice.
         */
        void update(boolean counting) {
            if (sensor == null) return;
            double dt = loopTimer.seconds();
            loopTimer.reset();
            if (!counting) return;
            double d = sensor.getDistance(DistanceUnit.MM);
            if (Double.isNaN(d) || Double.isInfinite(d)) return;
            distanceMm = d;
            if (Double.isNaN(baselineMm)) {
                baselineMm = d;
                return;
            }
            if (!seeing && d <= baselineMm - POLLEN_DIP_MM) {
                seeing = true;
                count++;
                if (count == POLLEN_FULL_COUNT) justFilled = true;
            } else if (seeing && d >= baselineMm - POLLEN_DIP_MM * POLLEN_RELEASE_FRACTION) {
                seeing = false;
            }
            if (!seeing) {
                double a = POLLEN_BASELINE_TAU_S <= 0 ? 1.0 : Math.min(1.0, dt / POLLEN_BASELINE_TAU_S);
                baselineMm += a * (d - baselineMm);
            }
        }

        void reset() {
            justFilled = false;
            count = 0;
        }
    }

    /**
     * Drives while RT is held: wheel lock (hold the spot on odometry), auto-align (heading from
     * HiveAligner), or both. Everything is a velocity through Road Runner's kinematics.
     */
    private void driveShotHold(Pose2d pose, boolean lockOn, boolean alignOn, boolean moveWhileAiming, double dt) {
        double x = pose.position.x, y = pose.position.y, h = pose.heading.toDouble();
        double wantVx, wantVy;
        if (lockOn && moveWhileAiming) {
            // The stick moves the locked spot; the lock then tracks it with the stick velocity as
            // feedforward, so driving makes no error and only an outside push gets corrected.
            double speed = AIMING_DRIVE_MAX_IN_S * (gamepad1.left_bumper ? MecaTank.PRECISION_SCALE : 1.0);
            double fwd = -gamepad1.left_stick_y * speed, left = -gamepad1.left_stick_x * speed;
            double ref = MecaTank.FIELD_CENTRIC ? driverForwardRef : h;
            wantVx = Math.cos(ref) * fwd - Math.sin(ref) * left;
            wantVy = Math.sin(ref) * fwd + Math.cos(ref) * left;
            double ddx = wantVx - stickVx, ddy = wantVy - stickVy;
            double d = Math.hypot(ddx, ddy), step = AIMING_DRIVE_ACCEL_IN_S2 * dt;
            if (d > step) {
                ddx *= step / d;
                ddy *= step / d;
            }
            stickVx += ddx;
            stickVy += ddy;
            double hx = holdPose.position.x + stickVx * dt, hy = holdPose.position.y + stickVy * dt;
            double lx = hx - x, ly = hy - y, lead = Math.hypot(lx, ly);
            if (lead > AIMING_LEASH_IN) {
                hx = x + lx * AIMING_LEASH_IN / lead;
                hy = y + ly * AIMING_LEASH_IN / lead;
            }
            holdPose = new Pose2d(hx, hy, holdPose.heading.toDouble());
            double ex = hx - x, ey = hy - y;
            double e = Math.hypot(ex, ey);
            double v = e < LOCK_DEADBAND_IN ? 0.0 : Math.min(LOCK_MAX_IN_S, LOCK_KP * e);
            cmdVx = stickVx + (e > 1e-9 ? ex / e * v : 0.0);
            cmdVy = stickVy + (e > 1e-9 ? ey / e * v : 0.0);
        } else if (lockOn) {
            double ex = holdPose.position.x - x, ey = holdPose.position.y - y;
            double e = Math.hypot(ex, ey);
            double v = e < LOCK_DEADBAND_IN ? 0.0 : Math.min(LOCK_MAX_IN_S, LOCK_KP * e);
            wantVx = e > 1e-9 ? ex / e * v : 0.0;
            wantVy = e > 1e-9 ? ey / e * v : 0.0;
            cmdVx = wantVx;
            cmdVy = wantVy;
        } else {
            double speed = ALIGN_DRIVE_MAX_IN_S * (gamepad1.left_bumper ? MecaTank.PRECISION_SCALE : 1.0);
            double fwd = -gamepad1.left_stick_y * speed, left = -gamepad1.left_stick_x * speed;
            double ref = MecaTank.FIELD_CENTRIC ? driverForwardRef : h;
            wantVx = Math.cos(ref) * fwd - Math.sin(ref) * left;
            wantVy = Math.sin(ref) * fwd + Math.cos(ref) * left;
            double ddx = wantVx - cmdVx, ddy = wantVy - cmdVy;
            double d = Math.hypot(ddx, ddy), step = ALIGN_DRIVE_ACCEL_IN_S2 * dt;
            if (d > step) {
                ddx *= step / d;
                ddy *= step / d;
            }
            cmdVx += ddx;
            cmdVy += ddy;
        }

        double turn = alignOn ? aligner.turnRate(pose, cmdVx, cmdVy, dt, !pollen.ready) : Double.NaN;
        if (Double.isNaN(turn)) {
            if (lockOn) {
                double err = holdPose.heading.toDouble() - h;
                while (err > Math.PI) err -= 2 * Math.PI;
                while (err <= -Math.PI) err += 2 * Math.PI;
                turn = Math.abs(Math.toDegrees(err)) < LOCK_HEADING_DEADBAND_DEG ? 0.0
                        : Range.clip(LOCK_HEADING_KP * err, -LOCK_MAX_TURN_RATE, LOCK_MAX_TURN_RATE);
            } else {
                turn = -gamepad1.right_stick_x * DRIVER_MAX_TURN_RATE;
            }
        } else if (lockOn) {
            // Aiming turns the robot about its centre, so the held spot is unchanged; only the
            // heading it holds follows the aim.
            holdPose = new Pose2d(holdPose.position, h);
        }
        holdNote = (lockOn ? String.format(moveWhileAiming ? "LOCKED, stick moves the spot (%.2f in off)%s"
                        : "WHEELS LOCKED, %.2f in off the spot%s", Math.hypot(holdPose.position.x - x, holdPose.position.y - y),
                        moveWhileAiming && !slowEnoughToFeed && (!pollen.ready || PAUSE_FEED_WHEN_TOO_FAST)
                                ? ", TOO FAST TO START FEEDING" : "")
                : "driving with the left stick")
                + (alignOn ? (aligner.hasTarget() ? (aligner.onTarget() ? ", ON TARGET" : ", aligning") : ", no CELL seen - heading held") : "");

        double c = Math.cos(h), sn = Math.sin(h);
        HiveAligner.driveRobotVelocity(mecaTank, c * cmdVx + sn * cmdVy, -sn * cmdVx + c * cmdVy, turn);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // ---- DRIVE SETUP - as driveTesting --------------------------------------------------------
        mecaTank = new MecaTank(hardwareMap, telemetry, new Pose2d(0, 0, 0));
        // MecaTank's internal MecanumDrive forces every hub to AUTO, so take MANUAL back and let
        // one clearCache() per loop define the read cycle.
        bulkRead = new BulkRead(hardwareMap);
        bulkRead.setManual();
        mecaTank.setAutoPoseUpdate(false);
        MecaTank.FIELD_CENTRIC = true;
        mecaTank.updatePoseEstimate();
        mecaTank.resetDriveHeading();

        // ---- INTAKE + SHOOTER SETUP ---------------------------------------------------------------
        rollers = hardwareMap.get(DcMotorEx.class, BiobuzzRobotConstants.rollers);
        rollers.setDirection(BiobuzzRobotConstants.intakeReversed != REVERSE_INTAKE
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rollers.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        try {
            transfer = hardwareMap.get(DcMotorEx.class, BiobuzzRobotConstants.transferRollers);
            transfer.setDirection(BiobuzzRobotConstants.transferReversed != REVERSE_TRANSFER
                    ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            transfer = null;
        }

        NGMotor.kLoad = BiobuzzRobotConstants.flywheelKLoad;
        NGMotor.kRamp = BiobuzzRobotConstants.flywheelKRamp;
        pollen = new Shooter("POLLEN", BiobuzzRobotConstants.pollenFlywheel, BiobuzzRobotConstants.pollenGate,
                BiobuzzRobotConstants.pollenFlywheelReversed != REVERSE_FLYWHEEL, BiobuzzRobotConstants.pollenFixedShootingVel);
        try {
            nectarGate = hardwareMap.get(Servo.class, BiobuzzRobotConstants.nectarGate);
            nectarGate.setPosition(BiobuzzRobotConstants.nectarGateClosedPos);
        } catch (Exception e) {
            nectarGate = null;
        }
        turret = new Turret(hardwareMap, telemetry, false);
        counter.init();   // looks the sensor up only; it is read just while POLLEN_COUNTER_ENABLED counts
        try {
            flowerRamp = new FlowerRamp(hardwareMap);
            flowerRamp.setPosition(BiobuzzRobotConstants.flowerRampStowedPos);
        } catch (Exception e) {
            flowerRamp = null;
        }

        telemetry.addLine("BIOBUZZ DRIVE + POLLEN SHOOTER TEST");
        telemetry.addLine("RT = shoot pollen   dpad right = flywheel on/off");
        telemetry.addLine("A = intake   B = reverse   RB = flower ramp   dpad up/down = target velocity");
        telemetry.addLine("Flywheel starts STOPPED.");
        if (pollen.motor == null) telemetry.addLine("POLLEN FLYWHEEL MISSING: " + pollen.fault);
        if (transfer == null) telemetry.addLine("TRANSFER MOTOR MISSING: '"
                + BiobuzzRobotConstants.transferRollers + "' - nothing can feed the flywheel");
        if (flowerRamp == null) telemetry.addLine("FLOWER RAMP MISSING: '" + BiobuzzRobotConstants.flowerRampLeft + "' / '" + BiobuzzRobotConstants.flowerRampRight + "'");
        telemetry.update();

        boolean alignAtInit = AUTO_ALIGN_ENABLED;
        if (alignAtInit) aligner = new HiveAligner(hardwareMap, mecaTank, AllianceSelector.red());
        while (!isStarted() && !isStopRequested()) {
            AllianceSelector.poll(gamepad1, gamepad2);
            if (aligner != null) aligner.setAlliance(AllianceSelector.red());
            telemetry.addLine("BIOBUZZ DRIVE + POLLEN SHOOTER TEST");
            AllianceSelector.show(telemetry);
            telemetry.addData("Wheel lock (RT)", WHEEL_LOCK_ENABLED ? "ON" : "off");
            telemetry.addData("Auto-align (RT)", aligner == null ? "off"
                    : "ON - aims at the up " + (AllianceSelector.red() ? "RED" : "BLUE") + " CELL, camera " + aligner.cameraState());
            if (pollen.motor == null) telemetry.addLine("POLLEN FLYWHEEL MISSING: " + pollen.fault);
            if (transfer == null) telemetry.addLine("TRANSFER MOTOR MISSING");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            if (aligner != null) aligner.close();
            return;
        }
        boolean red = AllianceSelector.red();
        if (aligner != null) aligner.setAlliance(red);
        Pose2d stored = red ? PoseStorage.getLastRedPose() : PoseStorage.getLastBluePose();
        boolean guessedPose = !(USE_AUTO_END_POSE && stored != null);
        mecaTank.setPoseEstimate(guessedPose ? PoseStorage.allianceToField(red, new Pose2d(
                BiobuzzRobotConstants.teleopDefaultStartX, BiobuzzRobotConstants.teleopDefaultStartY,
                Math.toRadians(BiobuzzRobotConstants.teleopDefaultStartHeadingDeg))) : stored);
        if (aligner != null) aligner.setFieldReferenced(guessedPose);
        mecaTank.updatePoseEstimate();
        mecaTank.resetDriveHeading();
        // Field-centric forward = away from our drivers in FIELD coordinates, so it is right from
        // the first loop whatever way the auto left the robot facing (Back/Options still re-zeroes).
        driverForwardRef = MecaTank.driverForwardHeading(red);
        mecaTank.setFieldCentricForward(driverForwardRef);

        telemetryTimer.reset();
        double lastLoopTime = System.nanoTime();
        long lastControlNanos = System.nanoTime();
        double loopMsMax = 0;

        while (!isStopRequested() && opModeIsActive()) {
            bulkRead.clearCache();
            turret.hold(0.0);
            boolean sendTelemetry = telemetryTimer.milliseconds() >= TELEMETRY_INTERVAL_MS;

            // =====================================================================================
            // DRIVE - gamepad1, as driveTesting (translation hold moved from A to dpad left)
            // =====================================================================================
            mecaTank.setFullSpeed(FULL_SPEED);
            boolean shootHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD
                    || gamepad2.right_trigger > TRIGGER_THRESHOLD;
            boolean lockOn = WHEEL_LOCK_ENABLED && shootHeld;
            if (gamepad2.back && !prevBack2) alignOffByDriver = !alignOffByDriver;
            prevBack2 = gamepad2.back;
            boolean alignOn = AUTO_ALIGN_ENABLED && aligner != null && shootHeld && !alignOffByDriver;
            boolean moveWhileAiming = DRIVE_WHILE_AIMING_ENABLED && lockOn && alignOn;
            // Full loop period, start to start. (lastLoopTime is stamped near the END of the loop for
            // the loop-time readout, so timing from it gave only the tail of the loop.)
            long nowNanos = System.nanoTime();
            double dt = Range.clip((nowNanos - lastControlNanos) / 1e9, 1e-4, 0.1);
            lastControlNanos = nowNanos;
            if (aligner != null || WHEEL_LOCK_ENABLED || mecaTank.smoothDriveNeedsPose()) {
                mecaTank.updatePoseEstimate();
            }
            Pose2d pose = mecaTank.getPoseEstimate();
            PoseVelocity2d velRobot = mecaTank.getMeasuredRobotVelocity();
            if (aligner != null) {
                aligner.update(nowNanos, pose, velRobot, dt);
                // Camera fix of x/y: the aligner has already moved its CELL estimates, so apply it now.
                double[] fix = aligner.takePoseCorrection();
                if (fix != null) {
                    pose = new Pose2d(pose.position.x + fix[0], pose.position.y + fix[1], pose.heading.toDouble());
                    mecaTank.setPoseEstimate(pose);
                    if (shotHoldActive && holdPose != null) {
                        holdPose = new Pose2d(holdPose.position.x + fix[0], holdPose.position.y + fix[1],
                                holdPose.heading.toDouble());
                    } else {
                        mecaTank.resetSmoothDriveState(velRobot);
                    }
                }
            }
            if (gamepad1.y && !prevY) MecaTank.FIELD_CENTRIC = !MecaTank.FIELD_CENTRIC;
            if (gamepad1.x && !prevX) MecaTank.HEADING_HOLD = !MecaTank.HEADING_HOLD;
            if (gamepad1.dpad_left && !prevLeft1) MecaTank.TRANSLATION_HOLD = !MecaTank.TRANSLATION_HOLD;
            if ((gamepad1.back && !prevBack) || (gamepad1.options && !prevOptions)) {
                mecaTank.resetDriveHeading();
                driverForwardRef = pose.heading.toDouble();
            }
            prevY = gamepad1.y;
            prevX = gamepad1.x;
            prevLeft1 = gamepad1.dpad_left;
            prevBack = gamepad1.back;
            prevOptions = gamepad1.options;

            if (lockOn || alignOn) {
                if (!shotHoldActive) {
                    shotHoldActive = true;
                    holdPose = pose;
                    double c = Math.cos(pose.heading.toDouble()), sn = Math.sin(pose.heading.toDouble());
                    double vx = velRobot == null ? 0 : velRobot.linearVel.x, vy = velRobot == null ? 0 : velRobot.linearVel.y;
                    cmdVx = c * vx - sn * vy;
                    cmdVy = sn * vx + c * vy;
                    if (alignOn) aligner.engage(pose, velRobot);
                    stickVx = 0;
                    stickVy = 0;
                    slowEnoughToFeed = true;
                }
                // gamepad2 BACK can switch auto-align off or on while RT is still held.
                if (aligner != null) {
                    if (alignOn && !aligner.engaged()) aligner.engage(pose, velRobot);
                    else if (!alignOn && aligner.engaged()) aligner.release();
                }
                driveShotHold(pose, lockOn, alignOn, moveWhileAiming, dt);
            } else {
                if (shotHoldActive) {
                    shotHoldActive = false;
                    if (aligner != null) aligner.release();
                    // Hand back from the robot's real motion: no lurch, heading hold re-latches here.
                    mecaTank.resetSmoothDriveState(velRobot);
                }
                mecaTank.setDrivePowersSmoothArcade(
                        gamepad1.left_stick_x, gamepad1.left_stick_y,
                        gamepad1.right_stick_x,
                        gamepad1.left_bumper, false);
            }

            // =====================================================================================
            // INTAKE - A toggles, B (hold) reverses, either pad
            // =====================================================================================
            if ((gamepad1.a && !prevA1) || (gamepad2.a && !prevA2)) intakeOn = !intakeOn;
            prevA1 = gamepad1.a;
            prevA2 = gamepad2.a;
            boolean reverseHeld = gamepad1.b || gamepad2.b;

            // =====================================================================================
            // FLOWER RAMP - RB toggles, either pad. Dropping it turns the intake on.
            // =====================================================================================
            if ((gamepad1.right_bumper && !prevRB1) || (gamepad2.right_bumper && !prevRB2)) {
                flowerRampDown = !flowerRampDown;
                if (flowerRampDown) intakeOn = true;
                if (flowerRamp != null) flowerRamp.setPosition(flowerRampDown
                        ? BiobuzzRobotConstants.flowerRampIntakePos : BiobuzzRobotConstants.flowerRampStowedPos);
            }
            prevRB1 = gamepad1.right_bumper;
            prevRB2 = gamepad2.right_bumper;

            // =====================================================================================
            // SHOOTER
            // =====================================================================================
            if ((gamepad1.dpad_right && !prevRight1) || (gamepad2.dpad_right && !prevRight2)) {
                flywheelOn = !flywheelOn;
            }
            prevRight1 = gamepad1.dpad_right;
            prevRight2 = gamepad2.dpad_right;

            boolean pollenFeed = gamepad1.right_trigger > TRIGGER_THRESHOLD
                    || gamepad2.right_trigger > TRIGGER_THRESHOLD;

            boolean up = (gamepad1.dpad_up && !prevUp1) || (gamepad2.dpad_up && !prevUp2);
            boolean down = (gamepad1.dpad_down && !prevDown1) || (gamepad2.dpad_down && !prevDown2);
            prevUp1 = gamepad1.dpad_up;
            prevUp2 = gamepad2.dpad_up;
            prevDown1 = gamepad1.dpad_down;
            prevDown2 = gamepad2.dpad_down;
            if (USE_VELOCITY_TABLE) {
                if (up) velocityTrim += VELOCITY_STEP;
                if (down) velocityTrim -= VELOCITY_STEP;
                // Held while the gate is open: one speed for the whole volley.
                if (!pollen.gateOpen) {
                    double hiveIn = aligner == null ? Double.NaN : aligner.distanceToHive(pose);
                    double base;
                    if (Double.isNaN(hiveIn)) {
                        base = BiobuzzRobotConstants.pollenFixedShootingVel;
                        velocityNote = aligner == null ? "fixed - no HIVE distance (auto-align off)"
                                : "fixed - no HIVE distance yet";
                    } else {
                        base = velocityTable.getVelocity(hiveIn);
                        velocityNote = String.format("table %.0f tps at %.1f in", base, hiveIn);
                    }
                    pollen.target = Math.max(0.0, base + velocityTrim);
                }
            } else {
                if (up) pollen.target += VELOCITY_STEP;
                if (down) pollen.target = Math.max(0.0, pollen.target - VELOCITY_STEP);
                velocityNote = "fixed (dpad steps)";
            }

            boolean aimReady = aligner == null || !aligner.engaged() || !aligner.hasTarget() || aligner.onTarget();
            if (moveWhileAiming) {
                double speed = velRobot == null ? 0.0 : Math.hypot(velRobot.linearVel.x, velRobot.linearVel.y);
                if (speed > AIMING_FEED_MAX_IN_S) slowEnoughToFeed = false;
                else if (speed < 0.8 * AIMING_FEED_MAX_IN_S) slowEnoughToFeed = true;
                aimReady &= slowEnoughToFeed;
            }
            pollen.update(flywheelOn || pollenFeed, pollenFeed, aimReady);

            // =====================================================================================
            // INTAKE + TRANSFER - one motor each. The transfer feeds the wheel once the pollen gate
            // is open and the wheel ready, and otherwise follows the intake (in with A, out with B)
            // so artifacts are carried up to the closed gate. A shot can drive the intake forward too.
            // =====================================================================================
            boolean transferring = pollen.ready
                    && (!moveWhileAiming || !PAUSE_FEED_WHEN_TOO_FAST || slowEnoughToFeed);
            pollen.drive(transferring);
            if (POLLEN_COUNTER_ENABLED) {
                // A finished shot empties the robot: the feed ran and the trigger is released.
                if (wasTransferring && !pollenFeed) counter.reset();
                counter.update(intakeOn && !reverseHeld && !pollenFeed && !transferring);
                if (counter.justFilled) {
                    intakeOn = false;
                    counter.justFilled = false;
                    ejecting = FULL_EJECT_S > 0;
                    ejectTimer.reset();
                }
            } else if (counter.justFilled) {
                counter.reset();
            }
            wasTransferring = transferring || (wasTransferring && pollenFeed);
            if (ejecting && (ejectTimer.seconds() >= FULL_EJECT_S || intakeOn || reverseHeld || pollenFeed)) ejecting = false;
            boolean unjamming = TRANSFER_REVERSE_ON_RELEASE && !pollenFeed && pollen.closing();
            double transferPower = transferring ? BiobuzzRobotConstants.TRANSFER_FEED_POWER
                    : pollenFeed ? 0.0
                    : unjamming ? -TRANSFER_RELEASE_REVERSE_POWER
                    : reverseHeld ? -BiobuzzRobotConstants.TRANSFER_INTAKE_POWER
                    : intakeOn ? BiobuzzRobotConstants.TRANSFER_INTAKE_POWER : 0.0;
            double rollerPower = transferring && BiobuzzRobotConstants.transferAlsoRunsIntake ? BiobuzzRobotConstants.transferPower
                    : reverseHeld ? BiobuzzRobotConstants.intakeReversePower
                    : ejecting ? BiobuzzRobotConstants.intakeReversePower
                    : intakeOn ? BiobuzzRobotConstants.intakePower : 0.0;
            if (rollerPower != lastRollerPower) {   // setPower is a hub round trip; skip repeats
                rollers.setPower(rollerPower);
                lastRollerPower = rollerPower;
            }
            if (transfer != null && transferPower != lastTransferPower) {
                transfer.setPower(transferPower);
                lastTransferPower = transferPower;
            }

            // =====================================================================================
            // TELEMETRY
            // =====================================================================================
            double now = System.nanoTime();
            double loopMs = (now - lastLoopTime) / 1e6;
            lastLoopTime = now;
            if (loopMs > loopMsMax) loopMsMax = loopMs;

            if (sendTelemetry) {
                telemetry.addLine("--- SHOOTER ---");
                pollen.telemetry();
                telemetry.addData("Flywheel held on", flywheelOn);
                telemetry.addData("Flywheel velocity", "%.0f tps  %s%s", pollen.target, velocityNote,
                        USE_VELOCITY_TABLE && velocityTrim != 0.0 ? String.format(", trim %+.0f", velocityTrim) : "");
                telemetry.addData("Nectar gate", nectarGate == null ? "not configured" : "held closed");
                telemetry.addData("Intake", "%.2f  %s", rollerPower,
                        transferring && BiobuzzRobotConstants.transferAlsoRunsIntake ? "pushing to transfer"
                                : reverseHeld ? "REVERSE (B held)"
                                : ejecting ? String.format("EJECTING extra pollen (%.1f / %.1f s)", ejectTimer.seconds(), FULL_EJECT_S)
                                : intakeOn ? "IN (A toggle)" : "off");
                telemetry.addData("Transfer", transfer == null ? "MISSING"
                        : String.format("%.2f  %s", transferPower, transferring ? "FEEDING"
                                : pollenFeed ? "waiting for gate / wheel"
                                : unjamming ? "REVERSE after release (unjam)"
                                : reverseHeld ? "REVERSE (B held)" : intakeOn ? "with intake" : "off"));
                if (POLLEN_COUNTER_ENABLED) {
                    if (counter.sensor == null) {
                        telemetry.addData("POLLEN count", "SENSOR MISSING - %s", counter.fault);
                    } else {
                        telemetry.addData("POLLEN count", "%d / %d%s", counter.count, POLLEN_FULL_COUNT,
                                counter.count >= POLLEN_FULL_COUNT ? "  FULL" : "");
                        telemetry.addData("   proximity", "%s  %.0f mm (usual %.0f mm, pollen below %.0f mm)",
                                counter.seeing ? "POLLEN" : "-", counter.distanceMm, counter.baselineMm,
                                counter.baselineMm - POLLEN_DIP_MM);
                    }
                }
                telemetry.addData("Flower ramp", (flowerRampDown ? "DOWN (intake)" : "stowed")
                        + (flowerRamp == null ? " - not configured" : "  " + flowerRamp.status()));

                if (shotHoldActive) {
                    telemetry.addData("SHOT HOLD", holdNote);
                }
                if (aligner != null) {
                    telemetry.addData("Auto-align", alignOffByDriver ? "OFF (gamepad2 BACK) - RT shoots without aiming"
                            : "on (gamepad2 BACK turns it off)");
                }
                if (aligner == null) {
                    telemetry.addData("HIVE distance", "unknown - auto-align is off (no camera)");
                } else {
                    double hiveIn = aligner.distanceToHive(pose);
                    telemetry.addData("HIVE distance", Double.isNaN(hiveIn) ? "unknown - our CELL not seen yet"
                            : String.format("%.1f in (%.2f ft) to %s", hiveIn, hiveIn / 12.0, aligner.distanceCellLabel(pose)));
                }
                if (aligner != null && (shotHoldActive || AUTO_ALIGN_ENABLED)) aligner.telemetry(telemetry);
                telemetry.addLine("--- DRIVE ---");
                telemetry.addData("FULL SPEED (temporary)", FULL_SPEED);
                telemetry.addData("Precision", gamepad1.left_bumper);
                telemetry.addData("Field centric", MecaTank.FIELD_CENTRIC);
                telemetry.addData("Heading hold", MecaTank.HEADING_HOLD);
                telemetry.addData("Translation hold", MecaTank.TRANSLATION_HOLD);
                mecaTank.smoothDriveTelemetry();
                telemetry.addData("Loop Time Max (ms)", loopMsMax);
                telemetry.update();
                loopMsMax = 0;
                telemetryTimer.reset();
            }
        }

        pollen.stop();
        turret.stop();
        if (aligner != null) aligner.close();
        rollers.setPower(0.0);
        if (transfer != null) transfer.setPower(0.0);
    }
}
