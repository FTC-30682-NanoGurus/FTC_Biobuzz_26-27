package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.BeamBreak;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.FlywheelVolleyAnalyzer;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveAligner;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.IndicatorLight;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.IntakeCurrentLimiter;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.IntakeJamGuard;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.LaunchVelocityTable;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.MecaTank;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.ShootOnTheMove;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.TransferJamGuard;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.Turret;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.TurretConstants;
import org.firstinspires.ftc.teamcode.library.BulkRead;
import org.firstinspires.ftc.teamcode.library.FlywheelShotControl;
import org.firstinspires.ftc.teamcode.library.NGMotor;
import org.firstinspires.ftc.teamcode.library.NGMotorFlywheelTuner;
import org.firstinspires.ftc.teamcode.roadrunner.PoseStorage;

/**
 * THE TURRET ROBOT'S TELEOP: one POLLEN flywheel on a motor turret, one intake motor, one transfer
 * motor, one gate servo, the camera fixed to the chassis facing forward. Everything
 * BiobuzzPollenTeleOp / BiobuzzShooterTeleOp have (drive, intake, flower ramp, POLLEN counter,
 * velocity table, gate-travel timing, transfer reverse on release, wheel lock, drive while aiming,
 * start pose from the last auto, camera pose fixes, our CELL on the robot's half) with the AIM done
 * by the TURRET instead of by turning the robot.
 *
 * <h2>Turret</h2>
 * The turret TRACKS ALL THE TIME (not only while shooting): it points the shot at our CELL on the
 * robot's half of the field (HiveAligner: odometry pose, CELLS seeded at their surveyed positions,
 * corrected by the camera whenever it sees their tags), compensating for the robot driving and
 * turning. A target outside the turret's travel (+-TurretConstants.TURRET_LIMIT_DEG) parks the
 * turret at the limit; with CHASSIS_ASSIST_ENABLED, while RT is held, the chassis then turns just
 * enough to bring it in range.
 * gamepad2 BACK switches tracking off (the turret motor then just brakes at power 0).
 * The travel is a FULL TURN (TURRET_LIMIT_DEG 180, cable limited): Turret.track waits briefly at the
 * cable limit when the CELL crosses behind the robot (with CHASSIS_ASSIST_ENABLED the chassis turns it back in while RT is held),
 * otherwise swings round the long way. SOTM_ENABLED = shoot on the move (ShootOnTheMove).
 *
 * <h2>Shooting</h2>
 * RT spins up (if not already spinning), and the gate opens once the wheel is at speed AND the
 * turret is ON TARGET (tracking on), then stays open until RT is released. The transfer waits for
 * the gate to swing open, then feeds until release; on release it runs backwards for
 * TRANSFER_RELEASE_REVERSE_MS so nothing jams under the closing gate. Camera pose fixes wait while
 * RT is held, so the aim cannot jump mid-volley.
 *
 * <h2>CONTROLS - gamepad 1 can do everything alone</h2>
 * <pre>
 * GAMEPAD 1
 *   Left stick .......... drive (field centric)       Right stick X ... turn
 *   LB (hold) precision                               Y field centric   X heading hold
 *   Dpad left ........... translation hold            Back / Options .. re-zero "forward" (point the robot
 *                                                     AWAY from the drivers first: also fixes the pose heading)
 *   A ................... intake + transfer on/off     B (hold) ........ both reverse
 *                         (a transfer jam while intaking switches the transfer off: A, B or RT clears it;
 *                          an INTAKE jam of IntakeJamGuard.JAM_TIME_S switches the intake off and the
 *                          indicator light on: A turns the intake back on, RT turns the light off)
 *                         (after the current limiter cut it: A turns it back on and re-checks)
 *   RB .................. flower ramp down/up (down also turns the intake on)
 *   Right trigger (hold)  SHOOT (wheel lock holds the spot while held; with AUTO_ALIGN_ENABLED the
 *                         chassis turns onto our CELL and the gate waits for ON TARGET)
 *   Dpad right .......... flywheel on/off (keep it spinning between shots)
 *   Dpad up / down ...... flywheel target +/- VELOCITY_STEP (a trim on the table)
 *
 * GAMEPAD 2 (optional)
 *   A / B / RB / RT / dpad right / dpad up+down ... same as gamepad 1
 *   BACK ................ turret tracking off -> MANUAL turret / back on;
 *   Right stick X ....... MANUAL turret (after BACK): left = turret left, right = turret right;
 *                         let go = turret locked there until the stick moves again;
 *                         BACK again = tracking back on AND the turret's position becomes the new 0
 *                         (REZERO_ON_TRACKING_RESUME): jog it to point straight FORWARD first
 *                         with AUTO_ALIGN_ENABLED: chassis auto-align off / back on
 *   X ................... clear the BEAM state: count to 0 and the "blocked" light off
 *
 * INIT: B = RED alliance, X = BLUE (either pad).  gamepad2 Y = re-zero the turret (face it FORWARD).
 *       gamepad1 dpad = which way the robot faces at START (no auto pose): up = away from drivers, left, right, down.
 * </pre>
 */
@Config
@TeleOp(name = BiobuzzTurretTeleOp.OPMODE_NAME, group = "!BioBuzz")
public class BiobuzzTurretTeleOp extends LinearOpMode {
    /**
     * Name on the Driver Station. Every BIOBUZZ auto pre-selects it (preselectTeleOp), so it is
     * already chosen when the auto ends; the "!BioBuzz" group sorts it above every other TeleOp.
     */
    public static final String OPMODE_NAME = "BioBuzz Turret TeleOp";

    public static double TELEMETRY_INTERVAL_MS = 200.0;
    /** TEMPORARY: no acceleration limits, linear sticks. See MecaTank.setFullSpeed. */
    public static boolean FULL_SPEED = true;

    // ---- flywheel ----------------------------------------------------------------------------
    /** One dpad press, TICKS/SECOND. */
    public static double VELOCITY_STEP = 10.0;
    /**
     * Flywheel velocity from LaunchVelocityTable by the distance from the shooter EXIT to the CELL
     * (Turret.exitDistanceIn), only changed while the gate is closed (one speed per volley). Dpad
     * trims on top. false = BiobuzzRobotConstants.pollenFixedShootingVel with dpad steps.
     */
    public static boolean USE_VELOCITY_TABLE = true;
    public static double TRIGGER_THRESHOLD = 0.3; //0.5
    /**
     * kP RECOVERY ANALYZER: while RT is held it records the wheel through the volley; on release it
     * prints, under "--- kP RECOVERY ---", what each ball did to the wheel and the exact
     * pollenKpRecovery to use next (raise / lower / keep). See FlywheelVolleyAnalyzer.
     */
    public static boolean KP_RECOVERY_ANALYZER = true;
    /**
     * MASTER SWITCH for the rapid-fire consistency features in NGMotor (velocity-gated + predictive
     * load boost, overshoot brake, hold integral). Each one also has its own switch, and every number,
     * under "FlywheelShotControl" on the dashboard. false = the original kLoad/kRamp law. Read live.
     * (STRICT_READY and FEED_METERING are also in FlywheelShotControl; they work with this on or off.)
     */
    public static boolean SHOT_CONTROL_ENABLED = true;
    /**
     * SPIN-UP MODE: full power whenever the wheel is more than FlywheelSpinUp.ENTER_BELOW_TPS below
     * target (from rest, or after the target was raised a lot) until it is about to reach target,
     * then the normal control takes over. Never while feeding. Numbers under "FlywheelSpinUp". Read live.
     * The autos use the same switch (Intake2_0).
     */
    public static boolean SPIN_UP_MODE = true;

    // ---- FTC Dashboard graphs ------------------------------------------------------------------
    /**
     * true = one dashboard packet EVERY LOOP with the flywheel numbers (smooth graphs of a whole
     * volley: target vs velocity etc.), and the text telemetry goes to the Driver Hub only (mixing
     * the two would make the dashboard telemetry panel flicker). false = the numbers are sent with
     * the normal text telemetry every TELEMETRY_INTERVAL_MS (too coarse to see single balls). Read at INIT.
     */
    public static boolean DASHBOARD_FAST_GRAPH = true;
    /** Minimum time between fast graph packets, ms (0 = every loop). */
    public static double GRAPH_INTERVAL_MS = 0.0;

    // ---- gate / transfer -----------------------------------------------------------------------
    /** Gate swing timing (no position feedback): REV Smart Robot Servo ~0.17 s per 60 deg on 5 V. */
    public static double GATE_SEC_PER_60_DEG = 0.20;
    public static double GATE_RANGE_DEG = 180.0;
    public static double GATE_SETTLE_MARGIN_MS = 0.25;
    public static boolean TRANSFER_REVERSE_ON_RELEASE = true;
    public static double TRANSFER_RELEASE_REVERSE_MS = 300;
    public static double TRANSFER_RELEASE_REVERSE_POWER = 1.0;
    /**
     * TRANSFER REVERSE BEFORE THE GATE OPENS: once RT is held and the wheel / aim are ready, the
     * transfer first runs backwards for TRANSFER_PRE_OPEN_REVERSE_MS (gate still closed, at
     * TRANSFER_RELEASE_REVERSE_POWER) to pull the pollen off the gate, THEN the gate opens, THEN the
     * transfer feeds once the gate has swung clear. Keep it a little shorter than
     * TRANSFER_RELEASE_REVERSE_MS. The BIOBUZZ autos use the same switch and time (Intake2_0.feedPollen).
     * false = the gate opens straight away, as before. Read live.
     */
    public static boolean TRANSFER_REVERSE_BEFORE_OPEN = true;
    public static double TRANSFER_PRE_OPEN_REVERSE_MS = 140; //150

    /**
     * INTAKE CURRENT LIMITER: turn the intake off when its current spikes to
     * IntakeCurrentLimiter.FULL_CURRENT_AMPS (4 POLLEN in the robot, rollers stalled). It turns back
     * on by itself after a volley, or with A - and if the current still spikes after A it is cut
     * again as soon as possible. Thresholds/timings live in IntakeCurrentLimiter (shared with
     * BiobuzzShooterTeleOp). Independent of the POLLEN counter. false = the intake runs until A
     * (or the counter) turns it off.
     */
    public static boolean INTAKE_CURRENT_LIMIT_ENABLED = false;
    /**
     * TRANSFER JAM GUARD: while the transfer runs at INTAKE speed (intake on with A - never while
     * shooting, reversing or unjamming), a current at or above TransferJamGuard.JAM_CURRENT_AMPS for
     * JAM_CONFIRM_MS switches the TRANSFER off (the intake rollers keep running unless
     * TRANSFER_JAM_STOPS_INTAKE). It stays off until A (intake toggle), B (reverse, to clear the jam)
     * or RT (shooting runs the transfer as usual). Thresholds live in TransferJamGuard. Read live.
     */
    public static boolean TRANSFER_JAM_GUARD_ENABLED = true;
    /** A transfer jam also switches the intake off (A turns both back on). */
    public static boolean TRANSFER_JAM_STOPS_INTAKE = false;
    /**
     * INTAKE JAM GUARD: while the intake runs in on A (transfer at INTAKE speed - never while shooting,
     * reversing or unjamming), a ROLLER current at or above IntakeJamGuard.JAM_CURRENT_AMPS for
     * IntakeJamGuard.JAM_TIME_S (1 s) switches the intake (rollers + intake-speed transfer) off and
     * turns the indicator light ON. A turns the intake back on; holding RT (shooting) turns the light
     * off. Never touches the transfer while it feeds a shot. TeleOp only (the autos do not use it).
     * Read live.
     */
    public static boolean INTAKE_JAM_GUARD_ENABLED = true;

    /** Flip each motor relative to BiobuzzRobotConstants, for this opmode only. Read at INIT. */
    public static boolean
            REVERSE_INTAKE = false,
            REVERSE_TRANSFER = false,
            REVERSE_FLYWHEEL = false;

    // ---- POLLEN counter (proximity of BiobuzzRobotConstants.colorSensor) -------------------------
    public static boolean POLLEN_COUNTER_ENABLED = false;
    public static int POLLEN_FULL_COUNT = 4;
    public static double POLLEN_DIP_MM = 10.0;
    public static double POLLEN_RELEASE_FRACTION = 0.5;
    public static double POLLEN_BASELINE_TAU_S = 0.5;
    /** After FULL, run the intake backwards this long, SECONDS (0 = no eject). */
    public static double FULL_EJECT_S = 1.5;

    // ---- BEAM BREAK modes + indicator light (BiobuzzRobotConstants.beamBreak / indicatorLight) -----
    /**
     * Master switch for the beam break: false = both modes below are off whatever they are set to,
     * and the indicator light belongs to the INTAKE JAM GUARD (on after an intake jam, off on RT).
     */
    public static boolean BEAM_BREAK_ENABLED = false;
    /**
     * TWO INDEPENDENT MODES for the IR break beam, each with its own switch (both read live):
     *
     * BEAM_BLOCKED_MODE - "the beam has been blocked too long = robot full".
     *   If the beam stays BROKEN for BEAM_BLOCKED_SEC without a break, the intake turns OFF and the
     *   light turns ON (LIGHT_HOLD_POS) and STAYS on, even after the beam clears. Otherwise the light
     *   is simply off - no flashes in this mode. Shooting clears it: as soon as RT actually feeds the
     *   shooter the light goes off (and stays off through the volley). gamepad2 X also clears it.
     *   One cut per block: A / RB can turn the intake back on, and it is cut again only after the
     *   beam has cleared and then been blocked for BEAM_BLOCKED_SEC again.
     */
    public static boolean BEAM_BLOCKED_MODE = false;
    public static double BEAM_BLOCKED_SEC = 1.0;

    /**
     * BEAM_COUNT_MODE - the pollen COUNTER below. Can run together with BEAM_BLOCKED_MODE: then
     * either one can cut the intake, and the light is on while either says so (the count mode's
     * flashes still show on top of an otherwise dark light).
     *
     * Counts POLLEN with the IR break beam and shows it on the dimmable indicator light (the same
     * flash/hold scheme as BeamBreakCounterTeleOp). There is no B toggle here - B is intake reverse -
     * so the direction comes from what the robot is doing when the beam breaks:
     *   counts DOWN while the transfer FEEDS THE SHOOTER (BEAM_COUNT_DOWN_WHILE_FEEDING) or the
     *   intake runs BACKWARDS - B held / eject (BEAM_COUNT_DOWN_WHILE_REVERSING); UP otherwise.
     *   The total never goes below 0. gamepad2 X resets it.
     * LIGHT: every counted break flashes at LIGHT_FLASH_POS for LIGHT_FLASH_SEC; while the total is
     * at least BEAM_FULL_COUNT it HOLDS at LIGHT_HOLD_POS (robot full), and the hold drops as soon
     * as a pollen leaves and the total falls below it. Read live.
     * FULL: a pollen counted IN that brings the total to BEAM_FULL_COUNT turns the intake OFF
     * (BEAM_FULL_STOPS_INTAKE). A or RB can turn it back on (e.g. after a miscount); the next pollen
     * counted in while still full turns it off again. BEAM_FULL_EJECT also runs the intake backwards
     * for FULL_EJECT_S, like the old distance-sensor counter - off by default, because with
     * BEAM_COUNT_DOWN_WHILE_REVERSING anything it pushes back out through the beam is counted down.
     */
    public static boolean BEAM_COUNT_MODE = false;
    public static int BEAM_FULL_COUNT = 4;
    public static boolean BEAM_FULL_STOPS_INTAKE = true;
    public static boolean BEAM_FULL_EJECT = false;
    public static boolean BEAM_COUNT_DOWN_WHILE_FEEDING = true;
    /**
     * SHOOTING EMPTIES THE ROBOT: as soon as RT actually starts feeding the shooter (gate open, wheel
     * ready) the count goes to 0 and stays there until RT is released, so pollen passing the beam
     * on the way out never count. Not on the RT press itself - a press that never feeds (wheel not
     * at speed, turret not on target) shoots nothing and keeps the count. Takes priority over
     * BEAM_COUNT_DOWN_WHILE_FEEDING.
     */
    public static boolean BEAM_RESET_ON_SHOT = true;
    public static boolean BEAM_COUNT_DOWN_WHILE_REVERSING = true;
    public static double LIGHT_FLASH_SEC = 0.12;
    public static double LIGHT_OFF_POS = 0.0;
    public static double LIGHT_FLASH_POS = 0.4;
    public static double LIGHT_HOLD_POS = 1.0;

    // ---- turret ---------------------------------------------------------------------------------
    /**
     * Turret tracks our CELL. false = the turret is CODE-LOCKED (position PID) at the angle it was
     * initialized in at START (turretLockDeg), so it holds that spot instead of coasting at power 0.
     * Read live (flipping it to false mid-match locks back to the START angle, not the current one).
     */
    public static boolean TURRET_TRACKING_ENABLED = true;
    /**
     * MANUAL TURRET (tracking on, switched off with gamepad2 BACK): gamepad2 RIGHT STICK X jogs the
     * turret - stick left = turret left, stick right = turret right - at up to GP2_JOG_MAX_DEG_S at full
     * stick (closed loop: the stick moves the target). Let go and the turret is LOCKED (position hold)
     * where it is until the stick moves again. Respects the travel limits. Read live.
     */
    public static double GP2_JOG_MAX_DEG_S = 90.0;
    /** Stick below this counts as released (turret locked). */
    public static double GP2_JOG_DEADBAND = 0.1;
    /** The jog target never runs further than this ahead of the turret, DEGREES (no swing on release). */
    public static double GP2_JOG_MAX_LEAD_DEG = 10.0;
    /**
     * MID-MATCH RE-ZERO: pressing gamepad2 BACK to leave MANUAL turret (tracking back on) makes the
     * turret's current position the new 0 = straight FORWARD. So: BACK, jog the turret with the right
     * stick until it points exactly straight forward, BACK again - re-zeroed without touching it.
     * Only jog away and back if you just want manual aim: the turret must face FORWARD when BACK
     * turns tracking back on. false = BACK only switches tracking back on. Read live.
     */
    public static boolean REZERO_ON_TRACKING_RESUME = true;
    /**
     * A camera pose correction moves the turret's aim at most this fast, DEGREES/SECOND, so the turret
     * glides onto the corrected aim instead of jumping (and shaking when corrections come quickly).
     * 0 = jump at once (the old behaviour). Read live.
     */
    /**
     * HIVE tip detection while tracking. false = the turret never switches CELL because of a tip (it
     * aims at our CELL on the robot's half of the field, by position only), no CELL up / down state,
     * and the camera keeps measuring while the HIVE swings. true = the old behaviour. Read live.
     */
    public static boolean TIP_DETECTION_ENABLED = false;
    public static double TURRET_FIX_BLEND_DEG_S = 120.0;   // was 20 (too slow)
    /** Camera on: corrects the CELL positions and the robot pose. false = odometry + surveyed CELLS only. Read at INIT. */
    public static boolean CAMERA_ENABLED = true;
    /** The gate waits for the turret to be ON TARGET (TurretConstants.AIM_READY_TOLERANCE_DEG). */
    public static boolean GATE_WAITS_FOR_TURRET = true;
    /**
     * CHASSIS ASSIST: while RT is held and the turret target is outside its travel (with the 360 travel
     * only while it waits at the cable limit) the chassis turns to bring it back in. false = never
     * (the turret swings round itself). Always off with SOTM_ENABLED. Read live.
     */
    public static boolean CHASSIS_ASSIST_ENABLED = false;

    // ---- SHOOT ON THE MOVE ------------------------------------------------------------------------
    /**
     * SHOOT ON THE MOVE (SOTM): shoot accurately while driving and turning at any speed. The turret
     * (tracking switches on by itself with this) aims at a VIRTUAL target that cancels the velocity
     * the POLLEN inherits from the moving shooter (iterated time of flight, latency prediction,
     * omega x r - see Biobuzz_subsystems/ShootOnTheMove, which holds every number), and the flywheel
     * speed comes from the velocity table at the VIRTUAL distance. While RT is held the robot drives
     * normally (no wheel lock, no chassis assist); the gate opens - and with SOTM_PAUSE_FEED_WHEN_INVALID
     * the transfer only feeds - while the shot solution is valid and the turret is within its
     * distance-scaled tolerance. NEEDS: ShootOnTheMove.TOF_TABLE measured and the velocity table tuned.
     * Ignored while AUTO_ALIGN_ENABLED or gamepad2 BACK has tracking off. Read live.
     */
    public static boolean SOTM_ENABLED = false;
    /** SOTM uses the velocity table even with USE_VELOCITY_TABLE false (range compensation needs it). */
    public static boolean SOTM_FORCES_VELOCITY_TABLE = true;
    /** SOTM: the flywheel target keeps following the virtual distance during a volley (not one speed per volley). */
    public static boolean SOTM_FLYWHEEL_FOLLOWS_WHILE_FEEDING = true;
    /** SOTM: the transfer pauses mid-volley while the solution is invalid or the turret is off target. */
    public static boolean SOTM_PAUSE_FEED_WHEN_INVALID = false;
    /** SOTM: once feeding, the aim tolerance is widened by this factor (no chopping on the edge). */
    public static double SOTM_FEEDING_TOLERANCE_SCALE = 1.5;

    // ---- chassis auto-align (as BiobuzzPollenTeleOp) ---------------------------------------------
    /**
     * AUTO-ALIGN while RT is held: the CHASSIS turns to aim at our CELL (HiveAligner.turnRate -
     * odometry runs the heading loop, the camera only corrects where the CELL is, if CAMERA_ENABLED),
     * exactly as BiobuzzPollenTeleOp did, and the gate waits for ON TARGET before the first artifact.
     * With the wheel lock it aims in place; without it the left stick still translates.
     * While it is on the turret is HELD STRAIGHT FORWARD (turret 0) and does not track, so the chassis
     * alone does the aiming (TURRET_TRACKING_ENABLED is ignored). gamepad2 BACK switches it off / on
     * during the match (RT then shoots straight ahead without aiming). Read live.
     */
    public static boolean AUTO_ALIGN_ENABLED = false;
    /**
     * Copy the shot geometry the chassis aim needs from TurretConstants every loop (turret held at
     * 0): HiveAligner.LAUNCHER_YAW_DEG = TURRET_MOUNT_OFFSET_DEG and the exit offsets from
     * TURRET_PIVOT_X/Y_IN + TURRET_SHOT_LATERAL_IN, so one measurement serves both aiming modes.
     * false = use HiveAligner's own LAUNCHER_* values as set on the dashboard.
     */
    public static boolean ALIGN_GEOMETRY_FROM_TURRET = true;
    /**
     * With turret tracking OFF, the HIVE distance - and so the velocity table - is measured exactly as
     * with tracking on: from the turret's shooter exit (aimed) to the CELL tracking would aim at
     * (HiveAligner.targetCellPoint: our CELL on the robot's half), from the odometry pose. So the
     * velocity is right anywhere on the field, whichever way the robot or turret points.
     * true = the old way: to the CELL the shooter is POINTED at (turret forward). Read live.
     */
    public static boolean DISTANCE_TO_POINTED_CELL = false;

    // ---- wheel lock / drive while aiming ---------------------------------------------------------
    /** While RT is held the robot holds the spot where RT was pressed against pushes. */
    public static boolean WHEEL_LOCK_ENABLED = true;
    public static double LOCK_KP = 6.5;
    public static double LOCK_MAX_IN_S = 30.0;
    public static double LOCK_DEADBAND_IN = 0.15;
    public static double LOCK_HEADING_KP = 6.0;
    public static double LOCK_HEADING_DEADBAND_DEG = 0.3;
    public static double LOCK_MAX_TURN_RATE = 4.0;
    /**
     * While RT is held the left stick moves the locked spot (the turret keeps aiming), so the robot
     * can be repositioned mid-volley. Artifacts start feeding only below AIMING_FEED_MAX_IN_S.
     */
    public static boolean DRIVE_WHILE_AIMING_ENABLED = false;
    public static double AIMING_DRIVE_MAX_IN_S = 14.0;
    public static double AIMING_FEED_MAX_IN_S = 11.0;
    public static boolean PAUSE_FEED_WHEN_TOO_FAST = false;
    public static double AIMING_LEASH_IN = 3.0;
    public static double AIMING_DRIVE_ACCEL_IN_S2 = 40.0;
    /** Without the wheel lock, RT held: left stick translation (in/s, in/s^2) and right stick turn (rad/s). */
    public static double SHOOT_DRIVE_MAX_IN_S = 40.0;
    public static double SHOOT_DRIVE_ACCEL_IN_S2 = 70.0;
    public static double DRIVER_MAX_TURN_RATE = 3.0;

    /** Start from the pose the last auto stored; else BiobuzzRobotConstants.teleopDefaultStart*. */
    public static boolean USE_AUTO_END_POSE = true;
    /**
     * gamepad1 Back / Options (re-zero "forward") also sets the POSE heading to "away from our drivers"
     * (field 90 red / -90 blue): point the robot straight away from the drivers and press it to fix a
     * wrong heading. The camera only corrects x / y, never the heading, so a wrong heading otherwise
     * stays for the whole match (odometry then adds every move along the wrong axis). Read live.
     */
    public static boolean BACK_RESETS_POSE_HEADING = true;

    // ---------------------------------------------------------------------------------------------

    private MecaTank mecaTank;
    private BulkRead bulkRead;
    private DcMotorEx rollers, transfer;
    private Turret turret;
    private HiveAligner aligner;
    private final LaunchVelocityTable velocityTable = new LaunchVelocityTable();
    private final ShootOnTheMove sotm = new ShootOnTheMove();
    /** This loop's SOTM solution (null = SOTM not active or no CELL known). */
    private ShootOnTheMove.Solution sotmSol = null;
    /** SOTM is aiming the turret this loop. */
    private boolean sotmActive = false;
    private Shooter pollen;
    private FlowerRamp flowerRamp;
    private final PollenCounter counter = new PollenCounter();
    private BeamPollenCounter beamCounter;
    private IntakeCurrentLimiter intakeLimiter;
    private TransferJamGuard jamGuard;
    private IntakeJamGuard intakeJamGuard;
    /** Intake switched off by the intake jam guard (until A / RB turns it back on). */
    private boolean intakeJammed = false;
    /** Indicator light on after an intake jam, until RT is held. */
    private boolean jamLight = false;
    /** Transfer switched off by the jam guard (until A, B or RT). */
    private boolean transferJammed = false;

    private double lastTransferPower = Double.NaN, lastRollerPower = Double.NaN;
    private double velocityTrim = 0.0;
    private String velocityNote = "fixed";
    private boolean intakeOn = false, flywheelOn = false, flowerRampDown = false;
    private boolean wasTransferring = false, ejecting = false;
    private final ElapsedTime ejectTimer = new ElapsedTime();

    private boolean trackingOffByDriver = false;
    /**
     * Turret angle (deg) captured at START - the position the turret was INITIALIZED in. When
     * TURRET_TRACKING_ENABLED is false the turret is code-locked here (position PID) instead of
     * being left at power 0. NaN until START (then the brake-at-0 path is used as a fallback).
     */
    private double turretLockDeg = Double.NaN;
    /** Manual-turret (gamepad2 BACK) lock / jog target, DEGREES; NaN = not in manual mode. */
    private double manualTurretDeg = Double.NaN;
    /** Camera pose fix waiting to be blended into the turret aim, and the part of its aim step still left, DEGREES. */
    private double[] pendingAimFix = null;
    private double aimFixOffsetDeg = 0.0;
    /** Last driver re-zero (telemetry), "" = none. */
    private String turretRezeroNote = "";
    /** Chassis auto-align is aiming this loop (AUTO_ALIGN_ENABLED, RT held, not switched off). */
    private boolean alignActive = false;
    /** This loop's turret aim: unclamped wanted angle (NaN = no target) and the chassis excess. */
    private double aimWantDeg = Double.NaN, aimExcessDeg = 0.0, hiveDistanceIn = Double.NaN;
    /** Which CELL hiveDistanceIn is measured to (telemetry). */
    private String distanceCell = null;
    private String aimNote = "";

    private boolean shotHoldActive = false;
    private Pose2d holdPose;
    private double cmdVx = 0, cmdVy = 0, stickVx = 0, stickVy = 0, driverForwardRef = 0;
    private boolean slowEnoughToFeed = true;
    private String holdNote = "";

    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private final FlywheelVolleyAnalyzer volleyAnalyzer = new FlywheelVolleyAnalyzer();
    private boolean prevY, prevX, prevBack, prevOptions, prevLeft1, prevBack2, prevX2;
    private boolean prevA1, prevA2, prevRight1, prevRight2, prevUp1, prevUp2, prevDown1, prevDown2, prevRB1, prevRB2;

    // =============================================================================================
    // Flywheel + gate (as BiobuzzPollenTeleOp's Shooter)
    // =============================================================================================
    private class Shooter {
        final NGMotor motor;
        String fault = "";
        final Servo gate;
        String gateFault = "";
        boolean gateOpen = false;
        double lastGatePos = Double.NaN;
        final ElapsedTime gateTimer = new ElapsedTime();
        final ElapsedTime closeTimer = new ElapsedTime(0);
        private boolean everClosedAfterOpen = false;
        double target;
        double velocity = 0.0;
        boolean spinningUp = false, ready = false, feeding = false, powerCut = true;
        /** Transfer reversing before the gate opens (TRANSFER_REVERSE_BEFORE_OPEN); preReverseDone = finished for this RT press. */
        boolean preReversing = false;
        private boolean preReverseDone = false;
        final ElapsedTime preReverseTimer = new ElapsedTime();
        private boolean armedThisLoop = false;
        /** Time the FILTERED speed has been inside READY_TOLERANCE_TPS / the 50 tps band. */
        final ElapsedTime strictBandTimer = new ElapsedTime(), looseBandTimer = new ElapsedTime();
        private boolean strictReady = false;
        /** Feed metering state (transfer paused while the wheel is deep in a dip). */
        boolean meterPaused = false;
        final ElapsedTime meterTimer = new ElapsedTime();

        Shooter(boolean reversed, double target) {
            this.target = target;
            NGMotor m = null;
            try {
                m = new NGMotor(hardwareMap, telemetry, BiobuzzRobotConstants.pollenFlywheel);
                m.init();
                m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
                m.setTelemetryEnabled(false);
                m.setShotControl(SHOT_CONTROL_ENABLED);
                m.setSpinUpMode(SPIN_UP_MODE);
            } catch (Exception e) {
                m = null;
                fault = "'" + BiobuzzRobotConstants.pollenFlywheel + "' not in the configuration";
            }
            motor = m;
            if (motor != null) applyGains(0.0);
            Servo g = null;
            try {
                g = hardwareMap.get(Servo.class, BiobuzzRobotConstants.pollenGate);
            } catch (Exception e) {
                gateFault = "'" + BiobuzzRobotConstants.pollenGate + "' not in the configuration";
            }
            gate = g;
            setGate(false);
        }

        boolean closing() {
            return everClosedAfterOpen && !gateOpen && closeTimer.milliseconds() < TRANSFER_RELEASE_REVERSE_MS;
        }

        void setGate(boolean open) {
            if (gate == null) open = false;
            if (open && !gateOpen) gateTimer.reset();
            if (!open && gateOpen) {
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

        private void applyGains(double velocityTarget) {
            double kps = BiobuzzRobotConstants.pollenKpStable;
            motor.setCustomVelocityPID(velocityTarget, kps, BiobuzzRobotConstants.pollenKI,
                    BiobuzzRobotConstants.pollenKD, BiobuzzRobotConstants.pollenKF);
            NGMotorFlywheelTuner.setStableKp(motor, kps);
            NGMotorFlywheelTuner.setRecoveryKp(motor, BiobuzzRobotConstants.pollenKpRecovery);
            NGMotorFlywheelTuner.setAlpha(motor, BiobuzzRobotConstants.pollenAlpha);
            NGMotorFlywheelTuner.setRecoveryThreshold(motor, BiobuzzRobotConstants.pollenRecoveryThreshold);
        }

        void update(boolean wantSpin, boolean wantFeed, boolean aimReady) {
            armedThisLoop = false;
            if (motor == null) {
                setGate(false);
                ready = false;
                return;
            }
            velocity = motor.getVelocity();
            updateStrictReady();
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
            if (!spinningUp || !wantFeed) {
                setGate(false);
                preReversing = false;
                preReverseDone = false;
            } else if (!gateOpen) {
                boolean go = readyToShoot() && aimReady;
                boolean wantPre = TRANSFER_REVERSE_BEFORE_OPEN && TRANSFER_PRE_OPEN_REVERSE_MS > 0;
                if (preReversing) {
                    // once started it always runs its full time, then the gate opens if still ready
                    if (preReverseTimer.milliseconds() >= TRANSFER_PRE_OPEN_REVERSE_MS) {
                        preReversing = false;
                        preReverseDone = true;
                    }
                } else if (go && wantPre && !preReverseDone) {
                    preReversing = true;
                    preReverseTimer.reset();
                }
                if (!preReversing && go && (preReverseDone || !wantPre)) setGate(true);
            }
            ready = gateOpen && (ready || (gateTimer.milliseconds() >= gateTravelMs() && readyToShoot()));
        }

        /**
         * STRICT READY: the filtered speed has stayed within READY_TOLERANCE_TPS for READY_SETTLE_MS
         * (falls back to the 50 tps check after READY_FALLBACK_MS so the gate can never lock out).
         */
        private void updateStrictReady() {
            double smooth = NGMotorFlywheelTuner.getSmoothedVelocity(motor);
            double err = Math.abs(target - smooth);
            if (!spinningUp || target <= 0 || err > FlywheelShotControl.READY_TOLERANCE_TPS) strictBandTimer.reset();
            if (!atSpeed()) looseBandTimer.reset();
            strictReady = spinningUp && target > 0
                    && (strictBandTimer.milliseconds() >= FlywheelShotControl.READY_SETTLE_MS
                    || looseBandTimer.milliseconds() >= FlywheelShotControl.READY_FALLBACK_MS);
        }

        boolean readyToShoot() {
            return FlywheelShotControl.STRICT_READY ? strictReady : atSpeed();
        }

        /**
         * FEED METERING: should the transfer pause this loop? Hysteresis on the filtered speed, and
         * never paused longer than FEED_PAUSE_MAX_S in one go.
         */
        boolean meterPause(boolean transferring) {
            if (!FlywheelShotControl.FEED_METERING || !transferring || motor == null) {
                meterPaused = false;
                return false;
            }
            double deficit = target - NGMotorFlywheelTuner.getSmoothedVelocity(motor);
            if (!meterPaused && deficit > FlywheelShotControl.FEED_PAUSE_DROP_TPS) {
                meterPaused = true;
                meterTimer.reset();
            } else if (meterPaused && (deficit <= FlywheelShotControl.FEED_RESUME_TPS
                    || meterTimer.seconds() >= FlywheelShotControl.FEED_PAUSE_MAX_S)) {
                meterPaused = false;
            }
            return meterPaused;
        }

        void drive(boolean loading) {
            feeding = loading;
            if (motor == null || armedThisLoop) return;
            motor.setShotControl(SHOT_CONTROL_ENABLED);
            motor.setSpinUpMode(SPIN_UP_MODE);
            if (spinningUp) {
                motor.targetVelocity = target;
                motor.updateFlywheels(feeding);
            } else {
                motor.targetVelocity = 0.0;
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
            preReversing = false;
            preReverseDone = false;
            if (motor == null) return;
            spinningUp = false;
            ready = false;
            feeding = false;
            powerCut = true;
            motor.targetVelocity = 0.0;
            motor.setAbsPower(0.0);
        }

        void telemetry() {
            if (motor == null) {
                telemetry.addData("POLLEN", "MISSING - " + fault);
            } else {
                telemetry.addData("POLLEN", "%s   target %.0f / actual %.0f tps   power %.2f",
                        !spinningUp ? "idle" : feeding ? "FEEDING" : preReversing ? "transfer reversing (gate opens next)"
                                : gateOpen && !ready ? "gate opening"
                                : atSpeed() ? "AT SPEED" : "spinning up",
                        target, velocity, motor.getPower());
            }
            telemetry.addData("   gate", gate == null ? "not configured - skipped (" + gateFault + ")"
                    : (gateOpen ? "OPEN" : "closed") + String.format(" (%.2f)", lastGatePos));
        }
    }

    static double gateTravelMs() {
        double deg = Math.abs(BiobuzzRobotConstants.pollenGateOpenPos - BiobuzzRobotConstants.pollenGateClosedPos) * GATE_RANGE_DEG;
        return deg / 60.0 * GATE_SEC_PER_60_DEG * 1000.0 + GATE_SETTLE_MARGIN_MS;
    }

    // =============================================================================================
    // POLLEN counter (as BiobuzzPollenTeleOp)
    // =============================================================================================
    private class PollenCounter {
        boolean justFilled = false;
        DistanceSensor sensor;
        String fault = "";
        double distanceMm = Double.NaN, baselineMm = Double.NaN;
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

    // =============================================================================================
    // BEAM BREAK POLLEN counter + dimmable indicator light (as BeamBreakCounterTeleOp)
    // =============================================================================================
    private class BeamPollenCounter {
        final BeamBreak beam;
        /**
         * goBILDA DIMMABLE light: pulse width = brightness, so it is driven with setRawPosition()
         * and IndicatorLight's color table is not used (as BeamBreakCounterTeleOp does it).
         */
        final IndicatorLight light;
        String lightState = "idle";
        private boolean countModeOn = false;
        private long nowNs = 0;

        // ---- BEAM_COUNT_MODE ----
        int total = 0;
        boolean countingDown = false;
        /** True only on the loop a pollen counted IN brought (or kept) the total at BEAM_FULL_COUNT. */
        boolean justFilled = false;
        private long flashUntilNs = 0;

        // ---- BEAM_BLOCKED_MODE ----
        /** Latched: the beam was blocked for BEAM_BLOCKED_SEC. Cleared only by a shot or gamepad2 X. */
        boolean blocked = false;
        /** True only on the loop the latch above was set - the loop to cut the intake on. */
        boolean justBlocked = false;
        private boolean blockTiming = false, blockFired = false;
        private long blockSinceNs = 0;

        // break timing, to see whether the loop is fast enough to catch every pollen
        private long breakStartNs = 0;
        private boolean haveBreakStart = false;
        double lastBreakMs = 0, shortestBreakMs = 0;

        BeamPollenCounter() {
            beam = new BeamBreak(hardwareMap, telemetry, BiobuzzRobotConstants.beamBreak);
            light = new IndicatorLight(hardwareMap, telemetry, BiobuzzRobotConstants.indicatorLight);
            setLight(LIGHT_OFF_POS);
        }

        boolean full() {
            return total >= Math.max(1, BEAM_FULL_COUNT);
        }

        /** How long the beam has been blocked right now, seconds (0 = clear or mode off). */
        double blockedForSec() {
            return blockTiming ? (nowNs - blockSinceNs) / 1e9 : 0.0;
        }

        /**
         * Call ONCE per loop after the bulk cache is cleared, with at least one mode on.
         * countDown = which way a break moves the count (count mode only).
         */
        void update(long nowNs, boolean countDown, boolean countMode, boolean blockedMode) {
            this.nowNs = nowNs;
            countModeOn = countMode;
            countingDown = countDown;
            justFilled = false;
            justBlocked = false;
            beam.update();

            if (beam.justBroke()) {
                if (countMode) {
                    if (countDown) {
                        if (total > 0) total--;     // 0 is a floor - no negative totals
                    } else {
                        total++;
                        justFilled = full();        // a pollen came IN and the robot is now full
                    }
                    flashUntilNs = nowNs + (long) (LIGHT_FLASH_SEC * 1e9);
                }
                breakStartNs = nowNs;
                haveBreakStart = true;
            }
            if (beam.justCleared() && haveBreakStart) {
                lastBreakMs = (nowNs - breakStartNs) / 1e6;
                if (shortestBreakMs == 0 || lastBreakMs < shortestBreakMs) shortestBreakMs = lastBreakMs;
                haveBreakStart = false;
            }

            if (!blockedMode) {
                blocked = false;
                blockTiming = blockFired = false;
            } else if (beam.isBroken()) {
                if (!blockTiming) {
                    blockTiming = true;
                    blockSinceNs = nowNs;
                } else if (!blockFired && nowNs - blockSinceNs >= (long) (BEAM_BLOCKED_SEC * 1e9)) {
                    blockFired = true;              // one cut per continuous block
                    blocked = true;
                    justBlocked = true;
                }
            } else {
                blockTiming = blockFired = false;   // beam clear: the latch stays, the timer restarts
            }
            refreshLight();
        }

        /**
         * Call every loop while a volley is feeding. Always clears the BLOCKED latch (and restarts
         * its timer, so pollen passing during the volley never trip it); clears the count too when
         * resetCount (BEAM_RESET_ON_SHOT). Unlike reset() it keeps the break diagnostics.
         */
        void shotFired(boolean resetCount) {
            blocked = justBlocked = false;
            blockTiming = blockFired = false;
            if (resetCount) {
                total = 0;
                justFilled = false;
            }
            refreshLight();
        }

        void reset() {
            beam.resetTripCount();
            total = 0;
            justFilled = false;
            flashUntilNs = 0;
            blocked = justBlocked = false;
            blockTiming = blockFired = false;
            haveBreakStart = false;
            lastBreakMs = shortestBreakMs = 0;
            refreshLight();
        }

        /** Light ON while blocked (blocked mode) or full (count mode); count-mode flashes; else off. */
        private void refreshLight() {
            boolean fullHold = countModeOn && full();
            boolean flashing = countModeOn && nowNs < flashUntilNs;
            lightState = blocked ? "ON (beam blocked)" : fullHold ? "HOLD (full)" : flashing ? "flash" : "idle";
            setLight(blocked || fullHold ? LIGHT_HOLD_POS : flashing ? LIGHT_FLASH_POS : LIGHT_OFF_POS);
        }

        /** IndicatorLight only writes to the hub when the position actually changes. */
        void setLight(double pos) {
            light.setRawPosition(pos);
            light.update();
        }

        void off() {
            lightState = "off";
            setLight(LIGHT_OFF_POS);
        }

        void telemetry(double worstLoopMs, boolean countMode, boolean blockedMode) {
            if (!beam.isConnected()) {
                telemetry.addData("BEAM", "MISSING - configure '" + BiobuzzRobotConstants.beamBreak
                        + "' as a Digital Device on a digital port");
            } else {
                telemetry.addData("BEAM", "%s   modes: %s%s", beam.isBroken() ? "BROKEN" : "clear",
                        blockedMode ? "BLOCKED " : "", countMode ? "COUNT" : "");
                if (blockedMode) {
                    telemetry.addData("   blocked", blocked ? "YES - intake stopped, light on until a shot"
                            : String.format("no (blocked %.2f / %.2f s)", blockedForSec(), BEAM_BLOCKED_SEC));
                }
                if (countMode) {
                    telemetry.addData("   pollen count", "%d / %d%s   counting %s", total, Math.max(1, BEAM_FULL_COUNT),
                            full() ? (BEAM_FULL_STOPS_INTAKE ? "  FULL - intake stopped" : "  FULL") : "",
                            countingDown ? "DOWN" : "UP");
                    if (beam.getSuppressedCount() > 0) {
                        telemetry.addData("   suppressed", "%d (refractory %.0f ms)", beam.getSuppressedCount(),
                                BeamBreak.REFRACTORY_SEC * 1000.0);
                    }
                    if (shortestBreakMs > 0) {
                        // A break must last about 2 loop periods (+ debounce) to be seen at all.
                        double margin = worstLoopMs > 0 ? shortestBreakMs / worstLoopMs : Double.NaN;
                        telemetry.addData("   break", "last %.0f ms  shortest %.0f ms  margin %.1fx%s",
                                lastBreakMs, shortestBreakMs, margin,
                                margin < 2.0 ? "  TOO TIGHT - pollen will be missed" : margin < 3.0 ? "  marginal" : "");
                    }
                }
            }
            telemetry.addData("   light", !light.isConnected() ? "MISSING - configure '" + BiobuzzRobotConstants.indicatorLight
                    + "' as a Servo" : String.format("%s (%.2f)", lightState, light.getPosition()));
        }
    }

    // =============================================================================================
    // Turret aim - every loop
    // =============================================================================================
    private void updateTurret(Pose2d pose, PoseVelocity2d velRobot, boolean shooting, boolean feeding, double dt) {
        boolean tracking = (TURRET_TRACKING_ENABLED || SOTM_ENABLED) && !trackingOffByDriver && aligner != null;
        sotmActive = false;
        sotmSol = null;
        if (tracking || AUTO_ALIGN_ENABLED) manualTurretDeg = Double.NaN;   // manual mode starts fresh each time
        aimWantDeg = Double.NaN;
        aimExcessDeg = 0.0;
        hiveDistanceIn = Double.NaN;
        distanceCell = null;
        if (AUTO_ALIGN_ENABLED) {
            turret.setTarget(0.0, 0.0);
            turret.update();
            if (ALIGN_GEOMETRY_FROM_TURRET) copyAlignGeometry();
            hiveDistanceIn = aligner.distanceToHive(pose);
            distanceCell = aligner.distanceCellLabel(pose);
            aimNote = trackingOffByDriver ? "AUTO-ALIGN OFF (gamepad2 BACK) - turret forward, RT shoots straight"
                    : "AUTO-ALIGN - turret held forward, RT turns the chassis onto the CELL"
                    + (turret.onTarget() ? "" : " (turret centring)");
            return;
        }
        if (!tracking) {
            // Turret control while NOT tracking:
            //  - TURRET_TRACKING_ENABLED false: CODE LOCK - hold the turret at the angle it was
            //    initialized in (turretLockDeg, captured at START) with the position PID, so it stays
            //    put against pushes/vibration instead of coasting at power 0.
            //  - otherwise (driver switched tracking off with gamepad2 BACK): brake at power 0, as before.
            boolean codeLock = !TURRET_TRACKING_ENABLED && !Double.isNaN(turretLockDeg);
            boolean manualJog = TURRET_TRACKING_ENABLED && trackingOffByDriver;
            String jogNote = "";
            if (manualJog) {
                // gamepad2 right stick jogs the turret; released = locked where it is.
                if (Double.isNaN(manualTurretDeg)) manualTurretDeg = turret.getAngleDeg();
                double stick = -gamepad2.right_stick_x;   // stick LEFT = + = turret LEFT (CCW)
                double rate = 0.0;
                if (Math.abs(stick) > GP2_JOG_DEADBAND) {
                    rate = stick * GP2_JOG_MAX_DEG_S;
                    double lead = GP2_JOG_MAX_LEAD_DEG, now = turret.getAngleDeg();
                    manualTurretDeg = Turret.clampAngle(Math.max(now - lead, Math.min(now + lead, manualTurretDeg + rate * dt)));
                    if (manualTurretDeg >= Turret.maxAngleDeg() || manualTurretDeg <= Turret.minAngleDeg()) rate = 0.0;
                    jogNote = "MOVING (gamepad2 right stick)";
                } else {
                    jogNote = String.format("LOCKED at %.1f deg (gamepad2 right stick moves it)", manualTurretDeg);
                }
                turret.setTarget(manualTurretDeg, rate);
                turret.update();
            } else if (codeLock) {
                manualTurretDeg = Double.NaN;
                turret.setTarget(turretLockDeg, 0.0);
                turret.update();
            } else {
                manualTurretDeg = Double.NaN;
                turret.setManualPower(0.0);
                turret.update();
            }
            // HIVE distance (velocity table, telemetry) with tracking off: the same distance tracking
            // would use (turret exit -> the CELL it would aim at, odometry pose), or with
            // DISTANCE_TO_POINTED_CELL the old distance to the CELL the shooter points at.
            if (ALIGN_GEOMETRY_FROM_TURRET) copyAlignGeometry();
            if (DISTANCE_TO_POINTED_CELL) {
                hiveDistanceIn = aligner.distanceToCellInLine(pose);
                distanceCell = aligner.lineCellLabel();
            } else {
                double[] tp = aligner.targetCellPoint(pose);
                hiveDistanceIn = tp == null ? Double.NaN : Turret.exitDistanceIn(pose, tp[0], tp[1]);
                distanceCell = aligner.targetCellLabel(pose);
            }
            aimNote = manualJog ? "tracking OFF (gamepad2 BACK) - MANUAL turret: " + jogNote
                    + (REZERO_ON_TRACKING_RESUME ? "  | BACK = tracking on, HERE becomes the new 0 (point it FORWARD first)" : "")
                    : codeLock
                    ? String.format("tracking disabled - turret LOCKED at init %.1f deg (code lock)", turretLockDeg)
                    : (trackingOffByDriver ? "tracking OFF (gamepad2 BACK)" : "tracking disabled")
                    + " - turret motor braked at power 0";
            return;
        }
        double[] aim = aligner.turretAimPoint(pose, !feeding);
        if (aim == null) {
            turret.setTarget(turret.getTargetDeg(), 0.0);
            turret.update();
            aimNote = "no CELL known yet - holding";
            return;
        }
        sotmActive = SOTM_ENABLED;
        double desired, ff;
        if (sotmActive) {
            // Shoot on the move: aim at the virtual target, distance = virtual distance (velocity table).
            sotmSol = sotm.solve(pose, aim[0], aim[1], turret.getAngleDeg(),
                    velocityTable.minDistance(), velocityTable.maxDistance());
            desired = sotmSol.turretDeg;
            ff = sotmSol.ffDegS;
        } else {
            double h = pose.heading.toDouble(), c = Math.cos(h), s = Math.sin(h);
            double vx = 0, vy = 0;
            if (velRobot != null) {
                vx = c * velRobot.linearVel.x - s * velRobot.linearVel.y;
                vy = s * velRobot.linearVel.x + c * velRobot.linearVel.y;
            }
            desired = Turret.aimAngleDeg(pose, aim[0], aim[1]);
            ff = Turret.aimRateDegS(pose, aim[0], aim[1], vx, vy, aligner.yawRate());
        }
        // CAMERA FIX BLEND: a pose correction steps the aim angle; feed that step in smoothly instead
        // (the turret then glides onto the corrected aim instead of jumping / shaking).
        if (pendingAimFix != null) {
            Pose2d before = new Pose2d(pose.position.x - pendingAimFix[0], pose.position.y - pendingAimFix[1], pose.heading.toDouble());
            aimFixOffsetDeg += Turret.normalizeDeg(Turret.aimAngleDeg(before, aim[0], aim[1]) - Turret.aimAngleDeg(pose, aim[0], aim[1]));
            pendingAimFix = null;
        }
        if (TURRET_FIX_BLEND_DEG_S <= 0) {
            aimFixOffsetDeg = 0.0;
        } else {
            double step = TURRET_FIX_BLEND_DEG_S * dt;
            aimFixOffsetDeg = Math.abs(aimFixOffsetDeg) <= step ? 0.0 : aimFixOffsetDeg - Math.copySign(step, aimFixOffsetDeg);
        }
        desired += aimFixOffsetDeg;
        // CAMERA ON THE TURRET: the camera's learned aim correction (the barrel really points
        // turretCorrectionDeg further left than the encoder says), so the turret is commanded less.
        desired -= aligner.turretCorrectionDeg();
        turret.track(desired, ff);
        turret.update();
        double want = turret.getTrackChosenDeg();
        aimWantDeg = want;
        // SOTM drives freely: no chassis assist (the turret swings round after its short wait instead).
        aimExcessDeg = sotmActive || !CHASSIS_ASSIST_ENABLED ? 0.0 : Turret.chassisExcessDeg(want);
        if (sotmActive) {
            hiveDistanceIn = sotmSol.virtualDistanceIn;
        } else {
            double[] dp = aligner.turretDistancePoint();
            hiveDistanceIn = dp == null ? Turret.exitDistanceIn(pose, aim[0], aim[1]) : Turret.exitDistanceIn(pose, dp[0], dp[1]);
        }
        distanceCell = aligner.turretCellLabel();
        String wrap = turret.wrapNote();
        aimNote = String.format("%s  want %.1f deg%s%s", aligner.turretCellLabel(), want,
                turret.wasLastCommandClamped() ? (sotmActive || !CHASSIS_ASSIST_ENABLED ? "  AT THE CABLE LIMIT" : shooting ? "  OUT OF TRAVEL - chassis turning" : "  OUT OF TRAVEL (RT turns the chassis)")
                        : (sotmActive ? turret.onTargetWithin(sotmSol.toleranceDeg) : turret.onTarget()) ? "  ON TARGET" : "  aiming",
                wrap.isEmpty() ? "" : "  (" + wrap + ")");
    }

    /**
     * SOTM: the shot solution is valid and the turret is within its distance-scaled tolerance
     * (widened by SOTM_FEEDING_TOLERANCE_SCALE once feeding). No CELL known = no aim to wait for.
     */
    private boolean sotmAimOk(boolean feeding) {
        if (sotmSol == null) return true;
        double tol = sotmSol.toleranceDeg * (feeding ? Math.max(1.0, SOTM_FEEDING_TOLERANCE_SCALE) : 1.0);
        return sotmSol.valid && turret.onTargetWithin(tol);
    }

    /** HiveAligner's shot geometry for a turret held at 0, from TurretConstants. */
    private static void copyAlignGeometry() {
        double psi = Math.toRadians(TurretConstants.TURRET_MOUNT_OFFSET_DEG);
        double lat = TurretConstants.TURRET_SHOT_LATERAL_IN;
        HiveAligner.LAUNCHER_YAW_DEG = TurretConstants.TURRET_MOUNT_OFFSET_DEG;
        // HiveAligner aims the line leaving (x, y) at yaw psi; a line through the pivot shifted
        // "lat" to the left of the barrel is the same line leaving these coordinates.
        HiveAligner.LAUNCHER_OFFSET_Y_IN = TurretConstants.TURRET_PIVOT_Y_IN + lat * Math.cos(psi);
        HiveAligner.POLLEN_LAUNCHER_OFFSET_X_IN = TurretConstants.TURRET_PIVOT_X_IN - lat * Math.sin(psi)
                + TurretConstants.TURRET_EXIT_FORWARD_IN * Math.cos(psi);
    }

    /** Turret aim (or the chassis auto-align) allows the gate to open. */
    private boolean aimReady() {
        if (alignActive) {
            // As BiobuzzPollenTeleOp: wait for ON TARGET once a CELL is known (none known = shoot).
            return !aligner.hasTarget() || aligner.onTarget();
        }
        if (AUTO_ALIGN_ENABLED) return true;
        if (sotmActive) return sotmAimOk(false);
        if (!GATE_WAITS_FOR_TURRET) return true;
        boolean tracking = TURRET_TRACKING_ENABLED && !trackingOffByDriver && aligner != null;
        if (!tracking || Double.isNaN(aimWantDeg)) return true;
        return turret.onTarget() && !turret.wasLastCommandClamped();
    }

    // =============================================================================================
    // Drive while RT is held: wheel lock and/or chassis assist for an out-of-travel aim
    // =============================================================================================
    private void driveShotHold(Pose2d pose, boolean lockOn, boolean moveWhileAiming, boolean alignOn, double dt) {
        double x = pose.position.x, y = pose.position.y, h = pose.heading.toDouble();
        if (lockOn && moveWhileAiming) {
            double speed = AIMING_DRIVE_MAX_IN_S * (gamepad1.left_bumper ? MecaTank.PRECISION_SCALE : 1.0);
            double fwd = -gamepad1.left_stick_y * speed, left = -gamepad1.left_stick_x * speed;
            double ref = MecaTank.FIELD_CENTRIC ? driverForwardRef : h;
            double wantVx = Math.cos(ref) * fwd - Math.sin(ref) * left;
            double wantVy = Math.sin(ref) * fwd + Math.cos(ref) * left;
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
            double ex = hx - x, ey = hy - y, e = Math.hypot(ex, ey);
            double v = e < LOCK_DEADBAND_IN ? 0.0 : Math.min(LOCK_MAX_IN_S, LOCK_KP * e);
            cmdVx = stickVx + (e > 1e-9 ? ex / e * v : 0.0);
            cmdVy = stickVy + (e > 1e-9 ? ey / e * v : 0.0);
        } else if (lockOn) {
            double ex = holdPose.position.x - x, ey = holdPose.position.y - y, e = Math.hypot(ex, ey);
            double v = e < LOCK_DEADBAND_IN ? 0.0 : Math.min(LOCK_MAX_IN_S, LOCK_KP * e);
            cmdVx = e > 1e-9 ? ex / e * v : 0.0;
            cmdVy = e > 1e-9 ? ey / e * v : 0.0;
        } else {
            double speed = SHOOT_DRIVE_MAX_IN_S * (gamepad1.left_bumper ? MecaTank.PRECISION_SCALE : 1.0);
            double fwd = -gamepad1.left_stick_y * speed, left = -gamepad1.left_stick_x * speed;
            double ref = MecaTank.FIELD_CENTRIC ? driverForwardRef : h;
            double wantVx = Math.cos(ref) * fwd - Math.sin(ref) * left;
            double wantVy = Math.sin(ref) * fwd + Math.cos(ref) * left;
            double ddx = wantVx - cmdVx, ddy = wantVy - cmdVy;
            double d = Math.hypot(ddx, ddy), step = SHOOT_DRIVE_ACCEL_IN_S2 * dt;
            if (d > step) {
                ddx *= step / d;
                ddy *= step / d;
            }
            cmdVx += ddx;
            cmdVy += ddy;
        }

        double turn = alignOn ? aligner.turnRate(pose, cmdVx, cmdVy, dt, !pollen.ready) : Double.NaN;
        boolean assist = Math.abs(aimExcessDeg) > 1e-6;
        if (!Double.isNaN(turn)) {
            // Aiming turns the robot about its centre: the held spot stays, its heading follows the aim.
            if (lockOn) holdPose = new Pose2d(holdPose.position, h);
        } else if (assist) {
            turn = Range.clip(TurretConstants.TURRET_CHASSIS_ASSIST_KP * Math.toRadians(aimExcessDeg),
                    -TurretConstants.TURRET_CHASSIS_ASSIST_MAX, TurretConstants.TURRET_CHASSIS_ASSIST_MAX);
            if (lockOn) holdPose = new Pose2d(holdPose.position, h);
        } else if (lockOn) {
            double err = holdPose.heading.toDouble() - h;
            while (err > Math.PI) err -= 2 * Math.PI;
            while (err <= -Math.PI) err += 2 * Math.PI;
            turn = Math.abs(Math.toDegrees(err)) < LOCK_HEADING_DEADBAND_DEG ? 0.0
                    : Range.clip(LOCK_HEADING_KP * err, -LOCK_MAX_TURN_RATE, LOCK_MAX_TURN_RATE);
        } else {
            turn = -gamepad1.right_stick_x * DRIVER_MAX_TURN_RATE;
        }
        holdNote = (lockOn ? String.format(moveWhileAiming ? "LOCKED, stick moves the spot (%.2f in off)%s"
                        : "WHEELS LOCKED, %.2f in off the spot%s", Math.hypot(holdPose.position.x - x, holdPose.position.y - y),
                moveWhileAiming && !slowEnoughToFeed && (!pollen.ready || PAUSE_FEED_WHEN_TOO_FAST) ? ", TOO FAST TO START FEEDING" : "")
                : "driving with the left stick")
                + (assist ? String.format(", chassis turning %.0f deg for the turret", aimExcessDeg) : "")
                + (alignOn ? (aligner.hasTarget() ? (aligner.onTarget() ? ", ON TARGET" : ", aligning")
                : ", no CELL known - heading held") : "");

        double c = Math.cos(h), sn = Math.sin(h);
        HiveAligner.driveRobotVelocity(mecaTank, c * cmdVx + sn * cmdVy, -sn * cmdVx + c * cmdVy, turn);
    }

    /** Where putFlywheelGraph writes: a TelemetryPacket (fast) or the normal telemetry. */
    private interface GraphSink { void put(String key, Object value); }

    /**
     * Every number worth graphing for flywheel tuning, all NUMERIC (the dashboard can only graph
     * numbers - formatted strings like "target 920 / actual 905" cannot be graphed). Suggested graphs:
     *   1. "fw target", "fw velocity", "fw velocity filtered", "fw target +tol", "fw target -tol"
     *   2. "fw power", "fw load term", "fw P term", "fw I term", "fw F term"
     *   3. "fw feeding", "fw load gate", "fw brake", "fw ready", "fw metering paused"
     */
    private void putFlywheelGraph(GraphSink out, double transferPower, double loopMs) {
        NGMotor m = pollen.motor;
        double tol = FlywheelShotControl.STRICT_READY ? FlywheelShotControl.READY_TOLERANCE_TPS
                : BiobuzzRobotConstants.flywheelAtSpeedTolerance;
        double target = pollen.spinningUp ? pollen.target : 0.0;
        out.put("fw target", target);
        out.put("fw target +tol", target + tol);
        out.put("fw target -tol", target - tol);
        out.put("fw velocity", pollen.velocity);
        if (m != null) {
            out.put("fw velocity filtered", m.getLastSmoothVelocity());
            out.put("fw velocity predicted", m.getLastPredictedVelocity());
            out.put("fw error", target - pollen.velocity);
            out.put("fw accel", m.getLastAccel());
            out.put("fw power", pollen.spinningUp ? m.getLastPower() : 0.0);
            out.put("fw load term", m.getLastLoadTerm());
            out.put("fw load gate", m.getLastLoadGate());
            out.put("fw P term", m.getLastPTerm());
            out.put("fw I term", m.getLastITerm());
            out.put("fw F term", m.getLastFTerm());
            out.put("fw hold integral", m.getHoldIntegral());
            out.put("fw brake", m.isBrakeActive() ? 1 : 0);
            out.put("fw spin-up", m.isSpinningUp() ? 1 : 0);
            out.put("fw ball count", m.getBallCount());
            out.put("fw dip now", m.getCurrentDipDepth());
            out.put("fw last dip", m.getLastDipDepth());
            out.put("fw last overshoot", m.getLastOvershoot());
            out.put("battery V", m.getLastVoltage());
        }
        out.put("fw feeding", pollen.feeding ? 1 : 0);
        out.put("fw ready", pollen.readyToShoot() ? 1 : 0);
        out.put("fw metering paused", pollen.meterPaused ? 1 : 0);
        out.put("transfer power", transferPower);
        if (!Double.isNaN(hiveDistanceIn)) out.put("hive distance in", hiveDistanceIn);
        if (sotmActive && sotmSol != null) {
            out.put("sotm valid", sotmSol.valid ? 1 : 0);
            out.put("sotm lead in", sotmSol.leadIn);
            out.put("sotm tof s", sotmSol.tofS);
            out.put("sotm speed in s", sotmSol.speedInS);
            out.put("sotm turret want deg", sotmSol.turretDeg);
            out.put("turret angle deg", turret.getAngleDeg());
            out.put("turret aim error deg", turret.getTargetDeg() - turret.getAngleDeg());
        }
        out.put("loop ms", loopMs);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        // Fast graph mode: text to the Driver Hub only, numbers to the dashboard every loop (below).
        final boolean fastGraph = DASHBOARD_FAST_GRAPH;
        final FtcDashboard dashboard = FtcDashboard.getInstance();
        if (!fastGraph) telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        final ElapsedTime graphTimer = new ElapsedTime();

        mecaTank = new MecaTank(hardwareMap, telemetry, new Pose2d(0, 0, 0));
        bulkRead = new BulkRead(hardwareMap);
        bulkRead.setManual();
        mecaTank.setAutoPoseUpdate(false);
        MecaTank.FIELD_CENTRIC = true;
        mecaTank.updatePoseEstimate();
        mecaTank.resetDriveHeading();

        rollers = hardwareMap.get(DcMotorEx.class, BiobuzzRobotConstants.rollers);
        rollers.setDirection(BiobuzzRobotConstants.intakeReversed != REVERSE_INTAKE
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rollers.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLimiter = new IntakeCurrentLimiter(rollers);
        intakeJamGuard = new IntakeJamGuard(rollers);
        try {
            transfer = hardwareMap.get(DcMotorEx.class, BiobuzzRobotConstants.transferRollers);
            transfer.setDirection(BiobuzzRobotConstants.transferReversed != REVERSE_TRANSFER
                    ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            transfer = null;
        }
        jamGuard = new TransferJamGuard(transfer);
        NGMotor.kLoad = BiobuzzRobotConstants.flywheelKLoad;
        NGMotor.kRamp = BiobuzzRobotConstants.flywheelKRamp;
        pollen = new Shooter(BiobuzzRobotConstants.pollenFlywheelReversed != REVERSE_FLYWHEEL,
                BiobuzzRobotConstants.pollenFixedShootingVel);
        counter.init();
        beamCounter = new BeamPollenCounter();
        try {
            flowerRamp = new FlowerRamp(hardwareMap);
            flowerRamp.setPosition(BiobuzzRobotConstants.flowerRampStowedPos);
        } catch (Exception e) {
            flowerRamp = null;
        }
        turret = new Turret(hardwareMap, telemetry, false);
        // INIT: the turret motor coasts (never powered before START), so it can be turned by hand to check the angle.
        turret.setFloat(true);
        aligner = new HiveAligner(hardwareMap, mecaTank, AllianceSelector.red(), CAMERA_ENABLED);

        boolean prevY2 = false;
        // Which way the robot faces at START when there is no auto pose, drivers' view (alliance frame):
        // dpad up = away from the drivers (90), left = 180, right = 0, down = toward the drivers (270).
        double startFacingDeg = BiobuzzRobotConstants.teleopDefaultStartHeadingDeg;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up) startFacingDeg = 90.0;
            if (gamepad1.dpad_left) startFacingDeg = 180.0;
            if (gamepad1.dpad_right) startFacingDeg = 0.0;
            if (gamepad1.dpad_down) startFacingDeg = 270.0;
            bulkRead.clearCache();
            AllianceSelector.poll(gamepad1, gamepad2);
            aligner.setAlliance(AllianceSelector.red());
            if (gamepad2.y && !prevY2) {
                turret.rezero();
                aligner.resetTurretCorrection();
            }
            prevY2 = gamepad2.y;
            turret.refresh();
            boolean red = AllianceSelector.red();
            Pose2d stored = red ? PoseStorage.getLastRedPose() : PoseStorage.getLastBluePose();
            telemetry.addLine("BIOBUZZ TURRET TELEOP");
            telemetry.addLine("RT = shoot   dpad right = flywheel on/off");
            telemetry.addLine("A = intake   B = reverse   RB = flower ramp   dpad up/down = velocity");
            AllianceSelector.show(telemetry);
            telemetry.addData("Start pose", USE_AUTO_END_POSE && stored != null
                    ? String.format("from the last auto: (%.1f, %.1f) %.0f deg  (wrong? set USE_AUTO_END_POSE false)",
                    stored.position.x, stored.position.y, Math.toDegrees(stored.heading.toDouble()))
                    : "DEFAULT - put the robot in our LOADING ZONE");
            if (!(USE_AUTO_END_POSE && stored != null)) {
                telemetry.addData("Robot faces at START", "%s  (gamepad1 dpad: up = away from drivers, left, right, down = toward drivers)",
                        startFacingDeg == 90.0 ? "AWAY FROM DRIVERS" : startFacingDeg == 180.0 ? "LEFT"
                                : startFacingDeg == 0.0 ? "RIGHT" : startFacingDeg == 270.0 ? "TOWARD DRIVERS"
                                : String.format("%.0f deg", startFacingDeg));
            }
            telemetry.addData("Turret zero", turret.keptAutoZero()
                    ? "kept from the AUTO (turret free to turn by hand now; face it FORWARD + gamepad2 Y to re-zero)"
                    : "set at INIT - turret must face FORWARD now (turn it by hand, then gamepad2 Y re-zeroes)");
            telemetry.addData("Turret angle", "%.1f deg (travel +-%.0f)", turret.getAngleDeg(), Turret.maxAngleDeg());
            telemetry.addData("Camera", CAMERA_ENABLED ? aligner.cameraState() : "off (odometry + surveyed CELLS)");
            telemetry.addData("Aiming", AUTO_ALIGN_ENABLED ? "CHASSIS AUTO-ALIGN on RT (turret held forward)"
                    : TURRET_TRACKING_ENABLED ? "turret tracking" : "none (turret locked at init angle)");
            if (!turret.isHardwareOk()) telemetry.addLine("TURRET MISSING: " + turret.getHardwareFault());
            if (pollen.motor == null) telemetry.addLine("POLLEN FLYWHEEL MISSING: " + pollen.fault);
            if (transfer == null) telemetry.addLine("TRANSFER MOTOR MISSING: '"
                    + BiobuzzRobotConstants.transferRollers + "' - nothing can feed the flywheel");
            if (flowerRamp == null) telemetry.addLine("FLOWER RAMP MISSING: '" + BiobuzzRobotConstants.flowerRampLeft + "' / '" + BiobuzzRobotConstants.flowerRampRight + "'");
            telemetry.addData("Intake current limiter", INTAKE_CURRENT_LIMIT_ENABLED
                    ? String.format("ON (%.2f A)", IntakeCurrentLimiter.FULL_CURRENT_AMPS) : "off");
            if (BEAM_BREAK_ENABLED && (BEAM_COUNT_MODE || BEAM_BLOCKED_MODE)) {
                if (!beamCounter.beam.isConnected()) {
                    telemetry.addLine("BEAM BREAK MISSING: '" + BiobuzzRobotConstants.beamBreak + "' (Digital Device)");
                } else {
                    beamCounter.beam.update();   // keeps the debounced state current while waiting
                    telemetry.addData("Beam", beamCounter.beam.isBroken()
                            ? "BROKEN - nothing in the way? check alignment / the 10k pull-up" : "clear");
                }
                if (!beamCounter.light.isConnected()) {
                    telemetry.addLine("INDICATOR LIGHT MISSING: '" + BiobuzzRobotConstants.indicatorLight + "' (Servo)");
                }
            }
            telemetry.update();
            idle();
        }
        turret.setFloat(false);
        // The turret is now powered at its INITIALIZED position: capture that angle so the code lock
        // (TURRET_TRACKING_ENABLED false) can hold it here instead of coasting at power 0.
        turret.refresh();
        turretLockDeg = turret.getAngleDeg();
        // Breaks seen during INIT are not pollen loaded in the match - start from 0.
        beamCounter.reset();
        if (isStopRequested()) {
            beamCounter.off();
            aligner.close();
            turret.stop();
            return;
        }
        boolean red = AllianceSelector.red();
        aligner.setAlliance(red);
        Pose2d stored = red ? PoseStorage.getLastRedPose() : PoseStorage.getLastBluePose();
        boolean guessedPose = !(USE_AUTO_END_POSE && stored != null);
        mecaTank.setPoseEstimate(guessedPose ? PoseStorage.allianceToField(red, new Pose2d(
                BiobuzzRobotConstants.teleopDefaultStartX, BiobuzzRobotConstants.teleopDefaultStartY,
                Math.toRadians(startFacingDeg))) : stored);
        aligner.setFieldReferenced(guessedPose);
        mecaTank.updatePoseEstimate();
        mecaTank.resetDriveHeading();
        // Field-centric forward = away from our drivers in FIELD coordinates, so it is right from
        // the first loop whatever way the auto left the robot facing (Back/Options still re-zeroes).
        driverForwardRef = MecaTank.driverForwardHeading(red);
        mecaTank.setFieldCentricForward(driverForwardRef);

        telemetryTimer.reset();
        long lastNanos = System.nanoTime();
        double loopMsMax = 0;
        double worstLoopMs = 0;   // since START (skipping the first loops), for the beam break margin
        long loopCount = 0;

        while (!isStopRequested() && opModeIsActive()) {
            bulkRead.clearCache();
            boolean sendTelemetry = telemetryTimer.milliseconds() >= TELEMETRY_INTERVAL_MS;
            long nowNanos = System.nanoTime();
            double dt = Range.clip((nowNanos - lastNanos) / 1e9, 1e-4, 0.1);
            loopMsMax = Math.max(loopMsMax, (nowNanos - lastNanos) / 1e6);
            if (++loopCount > 5) worstLoopMs = Math.max(worstLoopMs, (nowNanos - lastNanos) / 1e6);
            lastNanos = nowNanos;

            // ---- pose + camera -------------------------------------------------------------------
            mecaTank.setFullSpeed(FULL_SPEED);
            boolean shootHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD || gamepad2.right_trigger > TRIGGER_THRESHOLD;
            mecaTank.updatePoseEstimate();
            Pose2d pose = mecaTank.getPoseEstimate();
            PoseVelocity2d velRobot = mecaTank.getMeasuredRobotVelocity();
            sotm.updateVelocity(nowNanos, pose, velRobot);
            aligner.setHoldPose(shootHeld);
            aligner.setTipDetection(TIP_DETECTION_ENABLED);
            aligner.update(nowNanos, pose, velRobot, dt);
            double[] fix = aligner.takePoseCorrection();
            if (fix != null) {
                pendingAimFix = fix;   // updateTurret blends the aim jump this causes (TURRET_FIX_BLEND_DEG_S)
                pose = new Pose2d(pose.position.x + fix[0], pose.position.y + fix[1], pose.heading.toDouble());
                mecaTank.setPoseEstimate(pose);
                if (shotHoldActive && holdPose != null) {
                    holdPose = new Pose2d(holdPose.position.x + fix[0], holdPose.position.y + fix[1], holdPose.heading.toDouble());
                } else {
                    mecaTank.resetSmoothDriveState(velRobot);
                }
            }

            // ---- turret --------------------------------------------------------------------------
            if (gamepad2.back && !prevBack2) {
                // Leaving MANUAL turret (tracking back on): where the driver jogged it becomes the new 0.
                if (trackingOffByDriver && TURRET_TRACKING_ENABLED && !AUTO_ALIGN_ENABLED && REZERO_ON_TRACKING_RESUME) {
                    double oldDeg = turret.getAngleDeg();
                    turret.rezero();
                    aligner.resetTurretCorrection();   // the new zero is the true forward
                    if (!Double.isNaN(turretLockDeg)) turretLockDeg -= oldDeg;
                    manualTurretDeg = Double.NaN;
                    turretRezeroNote = String.format("re-zeroed by the driver (was %.1f deg)", oldDeg);
                }
                trackingOffByDriver = !trackingOffByDriver;
            }
            prevBack2 = gamepad2.back;
            updateTurret(pose, velRobot, shootHeld, pollen.feeding, dt);

            // ---- drive ---------------------------------------------------------------------------
            if (gamepad1.y && !prevY) MecaTank.FIELD_CENTRIC = !MecaTank.FIELD_CENTRIC;
            if (gamepad1.x && !prevX) MecaTank.HEADING_HOLD = !MecaTank.HEADING_HOLD;
            if (gamepad1.dpad_left && !prevLeft1) MecaTank.TRANSLATION_HOLD = !MecaTank.TRANSLATION_HOLD;
            if ((gamepad1.back && !prevBack) || (gamepad1.options && !prevOptions)) {
                if (BACK_RESETS_POSE_HEADING) {
                    // The robot is pointed straight away from the drivers: that IS the field heading.
                    pose = new Pose2d(pose.position.x, pose.position.y, MecaTank.driverForwardHeading(red));
                    mecaTank.setPoseEstimate(pose);
                    if (shotHoldActive && holdPose != null) holdPose = new Pose2d(holdPose.position, pose.heading.toDouble());
                }
                mecaTank.resetDriveHeading();
                driverForwardRef = pose.heading.toDouble();
            }
            prevY = gamepad1.y;
            prevX = gamepad1.x;
            prevLeft1 = gamepad1.dpad_left;
            prevBack = gamepad1.back;
            prevOptions = gamepad1.options;

            // SHOOT ON THE MOVE: RT never locks the wheels or turns the chassis - drive as normal.
            boolean lockOn = WHEEL_LOCK_ENABLED && shootHeld && !sotmActive;
            boolean moveWhileAiming = DRIVE_WHILE_AIMING_ENABLED && lockOn;
            boolean needAssist = shootHeld && Math.abs(aimExcessDeg) > 1e-6;
            alignActive = AUTO_ALIGN_ENABLED && shootHeld && !trackingOffByDriver;
            if (lockOn || needAssist || alignActive) {
                if (!shotHoldActive) {
                    shotHoldActive = true;
                    holdPose = pose;
                    double c = Math.cos(pose.heading.toDouble()), sn = Math.sin(pose.heading.toDouble());
                    double vx = velRobot == null ? 0 : velRobot.linearVel.x, vy = velRobot == null ? 0 : velRobot.linearVel.y;
                    cmdVx = c * vx - sn * vy;
                    cmdVy = sn * vx + c * vy;
                    stickVx = 0;
                    stickVy = 0;
                    slowEnoughToFeed = true;
                }
                // engage on RT, release if gamepad2 BACK switches it off while RT is still held
                if (alignActive && !aligner.engaged()) aligner.engage(pose, velRobot);
                else if (!alignActive && aligner.engaged()) aligner.release();
                driveShotHold(pose, lockOn, moveWhileAiming, alignActive, dt);
            } else {
                if (aligner.engaged()) aligner.release();
                if (shotHoldActive) {
                    shotHoldActive = false;
                    mecaTank.resetSmoothDriveState(velRobot);
                }
                mecaTank.setDrivePowersSmoothArcade(gamepad1.left_stick_x, gamepad1.left_stick_y,
                        gamepad1.right_stick_x, gamepad1.left_bumper, false);
            }

            // ---- intake / flower ramp ------------------------------------------------------------
            if ((gamepad1.a && !prevA1) || (gamepad2.a && !prevA2)) {
                intakeOn = !intakeOn;
                transferJammed = false;
                intakeJammed = false;
            }
            prevA1 = gamepad1.a;
            prevA2 = gamepad2.a;
            boolean reverseHeld = gamepad1.b || gamepad2.b;
            if ((gamepad1.right_bumper && !prevRB1) || (gamepad2.right_bumper && !prevRB2)) {
                flowerRampDown = !flowerRampDown;
                if (flowerRampDown) {
                    intakeOn = true;
                    intakeJammed = false;
                }
                if (flowerRamp != null) flowerRamp.setPosition(flowerRampDown
                        ? BiobuzzRobotConstants.flowerRampIntakePos : BiobuzzRobotConstants.flowerRampStowedPos);
            }
            prevRB1 = gamepad1.right_bumper;
            prevRB2 = gamepad2.right_bumper;

            // ---- shooter -------------------------------------------------------------------------
            if ((gamepad1.dpad_right && !prevRight1) || (gamepad2.dpad_right && !prevRight2)) flywheelOn = !flywheelOn;
            prevRight1 = gamepad1.dpad_right;
            prevRight2 = gamepad2.dpad_right;
            boolean up = (gamepad1.dpad_up && !prevUp1) || (gamepad2.dpad_up && !prevUp2);
            boolean down = (gamepad1.dpad_down && !prevDown1) || (gamepad2.dpad_down && !prevDown2);
            prevUp1 = gamepad1.dpad_up;
            prevUp2 = gamepad2.dpad_up;
            prevDown1 = gamepad1.dpad_down;
            prevDown2 = gamepad2.dpad_down;
            boolean useTable = USE_VELOCITY_TABLE || (sotmActive && SOTM_FORCES_VELOCITY_TABLE);
            if (useTable) {
                if (up) velocityTrim += VELOCITY_STEP;
                if (down) velocityTrim -= VELOCITY_STEP;
                if (!pollen.gateOpen || (sotmActive && SOTM_FLYWHEEL_FOLLOWS_WHILE_FEEDING)) {
                    double base;
                    if (Double.isNaN(hiveDistanceIn)) {
                        base = BiobuzzRobotConstants.pollenFixedShootingVel;
                        velocityNote = "fixed - no HIVE distance (tracking off or no CELL)";
                    } else {
                        base = velocityTable.getVelocity(hiveDistanceIn);
                        velocityNote = String.format(sotmActive ? "table %.0f tps at %.1f in (SOTM virtual)" : "table %.0f tps at %.1f in",
                                base, hiveDistanceIn);
                    }
                    pollen.target = Math.max(0.0, base + velocityTrim);
                }
            } else {
                if (up) pollen.target += VELOCITY_STEP;
                if (down) pollen.target = Math.max(0.0, pollen.target - VELOCITY_STEP);
                velocityNote = "fixed (dpad steps)";
            }

            boolean aimOk = aimReady();
            if (moveWhileAiming) {
                double speed = velRobot == null ? 0.0 : Math.hypot(velRobot.linearVel.x, velRobot.linearVel.y);
                if (speed > AIMING_FEED_MAX_IN_S) slowEnoughToFeed = false;
                else if (speed < 0.8 * AIMING_FEED_MAX_IN_S) slowEnoughToFeed = true;
                aimOk &= slowEnoughToFeed;
            }
            pollen.update(flywheelOn || shootHeld, shootHeld, aimOk);

            // ---- intake + transfer ---------------------------------------------------------------
            boolean transferring = pollen.ready && (!moveWhileAiming || !PAUSE_FEED_WHEN_TOO_FAST || slowEnoughToFeed)
                    && (!sotmActive || !SOTM_PAUSE_FEED_WHEN_INVALID || sotmAimOk(true));
            pollen.drive(transferring);
            if (KP_RECOVERY_ANALYZER && pollen.motor != null) {
                if (shootHeld && pollen.spinningUp && !volleyAnalyzer.isActive()) {
                    double volts = 12.0;
                    try {   // one hub read per volley, not per loop
                        volts = hardwareMap.voltageSensor.iterator().next().getVoltage();
                    } catch (Exception ignored) { }
                    volleyAnalyzer.begin(BiobuzzRobotConstants.pollenKpRecovery, BiobuzzRobotConstants.pollenKpStable,
                            BiobuzzRobotConstants.pollenKF, BiobuzzRobotConstants.pollenRecoveryThreshold,
                            BiobuzzRobotConstants.flywheelAtSpeedTolerance, volts, NGMotor.kLoad, NGMotor.kRamp);
                }
                if (volleyAnalyzer.isActive()) {
                    volleyAnalyzer.sample(nowNanos / 1e9, pollen.target, pollen.velocity,
                            NGMotorFlywheelTuner.getSmoothedVelocity(pollen.motor), transferring,
                            pollen.motor.isShotControl() ? pollen.motor.getLastPower() : Double.NaN);
                    if (!shootHeld || !pollen.spinningUp) volleyAnalyzer.end();
                }
            }
            boolean volleyEnded = wasTransferring && !shootHeld;
            if (POLLEN_COUNTER_ENABLED) {
                if (wasTransferring && !shootHeld) counter.reset();
                counter.update(intakeOn && !reverseHeld && !shootHeld && !transferring);
                if (counter.justFilled) {
                    intakeOn = false;
                    counter.justFilled = false;
                    ejecting = FULL_EJECT_S > 0;
                    ejectTimer.reset();
                }
            } else if (counter.justFilled) {
                counter.reset();
            }
            wasTransferring = transferring || (wasTransferring && shootHeld);
            // INTAKE CURRENT LIMITER - before the powers below, so a trip cuts the intake this loop.
            if (INTAKE_CURRENT_LIMIT_ENABLED) {
                if (volleyEnded && intakeLimiter.isFull()) {   // POLLEN shot: intake back on
                    intakeLimiter.clearFull();
                    intakeOn = true;
                }
                if (intakeLimiter.update(intakeOn && !reverseHeld && !shootHeld && !transferring)) intakeOn = false;
            } else {
                intakeLimiter.reset();
            }
            if (ejecting && (ejectTimer.seconds() >= FULL_EJECT_S || intakeOn || reverseHeld || shootHeld)) ejecting = false;

            // ---- BEAM BREAK POLLEN count + indicator light -------------------------------------
            // Every loop (reads come from this loop's bulk cache). BEFORE the motor powers below, so
            // a FULL count cuts the intake this same loop.
            if (gamepad2.x && !prevX2) beamCounter.reset();
            prevX2 = gamepad2.x;
            boolean beamCountMode = BEAM_BREAK_ENABLED && BEAM_COUNT_MODE;
            boolean beamBlockedMode = BEAM_BREAK_ENABLED && BEAM_BLOCKED_MODE;
            if (beamCountMode || beamBlockedMode) {
                boolean countDown = (BEAM_COUNT_DOWN_WHILE_FEEDING && transferring)
                        || (BEAM_COUNT_DOWN_WHILE_REVERSING && (reverseHeld || ejecting));
                beamCounter.update(nowNanos, countDown, beamCountMode, beamBlockedMode);
                // wasTransferring: true from the first feed of this volley until RT is released.
                if (wasTransferring) {
                    // A shot clears BLOCKED always, and the count when BEAM_RESET_ON_SHOT.
                    beamCounter.shotFired(beamCountMode && BEAM_RESET_ON_SHOT);
                } else {
                    if (beamBlockedMode && beamCounter.justBlocked) intakeOn = false;
                    if (beamCountMode && beamCounter.justFilled && BEAM_FULL_STOPS_INTAKE) {
                        intakeOn = false;
                        if (BEAM_FULL_EJECT && FULL_EJECT_S > 0) {
                            ejecting = true;
                            ejectTimer.reset();
                        }
                    }
                }
            }

            boolean unjamming = TRANSFER_REVERSE_ON_RELEASE && !shootHeld && pollen.closing();
            boolean meterPaused = pollen.meterPause(transferring);
            // TRANSFER JAM GUARD: only while the transfer would run at intake speed (the last branch below)
            if (shootHeld || reverseHeld || !TRANSFER_JAM_GUARD_ENABLED) transferJammed = false;
            boolean intakeTransfer = intakeOn && !transferring && !pollen.preReversing && !shootHeld
                    && !unjamming && !reverseHeld;
            if (jamGuard.update(TRANSFER_JAM_GUARD_ENABLED && intakeTransfer && !transferJammed && transfer != null)) {
                transferJammed = true;
                if (TRANSFER_JAM_STOPS_INTAKE) intakeOn = false;
            }
            // INTAKE JAM GUARD: rollers running in on A (intake-speed transfer); never while shooting.
            if (intakeJamGuard.update(INTAKE_JAM_GUARD_ENABLED && intakeTransfer)) {
                intakeOn = false;
                intakeJammed = true;
                jamLight = true;
                intakeTransfer = false;
            }
            if (shootHeld || !INTAKE_JAM_GUARD_ENABLED) jamLight = false;
            if (!INTAKE_JAM_GUARD_ENABLED) intakeJammed = false;
            if (!(beamCountMode || beamBlockedMode)) {
                beamCounter.lightState = jamLight ? "ON (intake jammed)" : "off";
                beamCounter.setLight(jamLight ? LIGHT_HOLD_POS : LIGHT_OFF_POS);
            }
            double transferPower = transferring ? (meterPaused ? FlywheelShotControl.FEED_PAUSE_POWER
                    : BiobuzzRobotConstants.TRANSFER_FEED_POWER)
                    : pollen.preReversing ? -TRANSFER_RELEASE_REVERSE_POWER
                    : shootHeld ? 0.0
                    : unjamming ? -TRANSFER_RELEASE_REVERSE_POWER
                    : reverseHeld ? -BiobuzzRobotConstants.TRANSFER_INTAKE_POWER
                    : intakeOn && !transferJammed ? BiobuzzRobotConstants.TRANSFER_INTAKE_POWER : 0.0;
            double rollerPower = transferring && BiobuzzRobotConstants.transferAlsoRunsIntake
                    ? (meterPaused ? 0.0 : BiobuzzRobotConstants.transferPower)
                    : reverseHeld ? BiobuzzRobotConstants.intakeReversePower
                    : ejecting ? BiobuzzRobotConstants.intakeReversePower
                    : intakeOn ? BiobuzzRobotConstants.intakePower : 0.0;
            if (rollerPower != lastRollerPower) {
                rollers.setPower(rollerPower);
                lastRollerPower = rollerPower;
            }
            if (transfer != null && transferPower != lastTransferPower) {
                transfer.setPower(transferPower);
                lastTransferPower = transferPower;
            }

            // ---- dashboard graphs ----------------------------------------------------------------
            double loopMs = dt * 1000.0;
            if (fastGraph && graphTimer.milliseconds() >= GRAPH_INTERVAL_MS) {
                graphTimer.reset();
                TelemetryPacket packet = new TelemetryPacket();
                putFlywheelGraph(packet::put, transferPower, loopMs);
                packet.put("pollen count (beam)", beamCounter.total);
                packet.put("beam broken", beamCounter.beam.isBroken() ? 1 : 0);
                packet.put("beam blocked (latched)", beamCounter.blocked ? 1 : 0);
                packet.addLine("Fast graph mode: text telemetry is on the Driver Hub (DASHBOARD_FAST_GRAPH)");
                dashboard.sendTelemetryPacket(packet);
            }

            // ---- telemetry -----------------------------------------------------------------------
            if (sendTelemetry) {
                if (!fastGraph) putFlywheelGraph((k, v) -> telemetry.addData(k, v), transferPower, loopMs);
                telemetry.addLine("--- TURRET ---");
                telemetry.addData("Aim", aimNote);
                if (!turretRezeroNote.isEmpty()) telemetry.addData("Turret zero", turretRezeroNote);
                if (TurretConstants.CAMERA_ON_TURRET && HiveAligner.TURRET_CORRECTION_ENABLED) {
                    telemetry.addData("Aim correction", "%+.2f deg from %d frames (camera on turret; + = barrel points further left than the encoder)",
                            aligner.turretCorrectionDeg(), aligner.turretCorrectionFrames());
                }
                if (sotmActive && sotmSol != null) {
                    telemetry.addData("SOTM", "%s  %.0f in/s  lead %.1f in  TOF %.2f s  virtual %.1f in (real %.1f)  tol %.1f deg  it %d",
                            sotmSol.valid ? "VALID" : "HOLD - " + sotmSol.reason, sotmSol.speedInS, sotmSol.leadIn, sotmSol.tofS,
                            sotmSol.virtualDistanceIn, sotmSol.realDistanceIn, sotmSol.toleranceDeg, sotmSol.iterations);
                } else if (SOTM_ENABLED) {
                    telemetry.addData("SOTM", AUTO_ALIGN_ENABLED ? "off - AUTO_ALIGN_ENABLED wins" : trackingOffByDriver
                            ? "off - tracking off (gamepad2 BACK)" : "waiting for a CELL");
                }
                turret.telemetry();
                telemetry.addData("HIVE distance (exit)", Double.isNaN(hiveDistanceIn) ? "unknown"
                        : String.format("%.1f in (%.2f ft) to %s", hiveDistanceIn, hiveDistanceIn / 12.0,
                        distanceCell == null ? "?" : distanceCell));
                telemetry.addLine("--- SHOOTER ---");
                pollen.telemetry();
                telemetry.addData("Flywheel held on", flywheelOn);
                if (pollen.motor != null) {
                    NGMotor m = pollen.motor;
                    telemetry.addData("Shot control", SHOT_CONTROL_ENABLED
                            ? String.format("ON  boost %.2f (gate %.0f%%)%s  holdI %+.3f  balls %d  last dip %.0f  overshoot %.0f tps",
                            m.getLastLoadTerm(), 100 * m.getLastLoadGate(), m.isBrakeActive() ? "  BRAKING" : "",
                            m.getHoldIntegral(), m.getBallCount(), m.getLastDipDepth(), m.getLastOvershoot())
                            : "OFF (original kLoad/kRamp)");
                    telemetry.addData("Ready gate", FlywheelShotControl.STRICT_READY
                            ? String.format("strict +-%.0f tps for %.0f ms: %s", FlywheelShotControl.READY_TOLERANCE_TPS,
                            FlywheelShotControl.READY_SETTLE_MS, pollen.readyToShoot() ? "READY" : "settling")
                            : "loose (+-" + BiobuzzRobotConstants.flywheelAtSpeedTolerance + " tps)");
                    if (FlywheelShotControl.FEED_METERING) telemetry.addData("Feed metering", meterPaused ? "PAUSED (wheel recovering)" : "feeding");
                }
                if (KP_RECOVERY_ANALYZER && !volleyAnalyzer.report().isEmpty()) {
                    telemetry.addLine("--- kP RECOVERY (last volley) ---");
                    for (String line : volleyAnalyzer.report()) telemetry.addLine(line);
                }
                telemetry.addData("Flywheel velocity", "%.0f tps  %s%s", pollen.target, velocityNote,
                        USE_VELOCITY_TABLE && velocityTrim != 0.0 ? String.format(", trim %+.0f", velocityTrim) : "");
                telemetry.addData("Intake", "%.2f  %s", rollerPower,
                        transferring && BiobuzzRobotConstants.transferAlsoRunsIntake ? "pushing to transfer"
                                : reverseHeld ? "REVERSE (B held)"
                                : ejecting ? String.format("EJECTING extra pollen (%.1f / %.1f s)", ejectTimer.seconds(), FULL_EJECT_S)
                                : intakeOn ? "IN (A toggle)"
                                : intakeJammed ? "OFF - JAMMED (intake jam guard), A turns it back on"
                                : BEAM_BLOCKED_MODE && beamCounter.blocked ? "OFF - FULL (beam blocked), A turns it back on"
                                : BEAM_COUNT_MODE && BEAM_FULL_STOPS_INTAKE && beamCounter.full() ? "OFF - FULL (beam count), A turns it back on"
                                : INTAKE_CURRENT_LIMIT_ENABLED && intakeLimiter.isFull() ? "OFF - FULL (current limiter), A re-checks" : "off");
                telemetry.addData("Intake current", INTAKE_CURRENT_LIMIT_ENABLED ? intakeLimiter.status() : "limiter off");
                telemetry.addData("Intake jam", !INTAKE_JAM_GUARD_ENABLED ? "guard off"
                        : intakeJammed ? String.format("JAMMED - intake OFF (tripped at %.2f A, limit %.2f A for %.1f s) - A turns it on",
                        intakeJamGuard.getTripAmps(), IntakeJamGuard.JAM_CURRENT_AMPS, IntakeJamGuard.JAM_TIME_S)
                        : Double.isNaN(intakeJamGuard.getAmps()) ? String.format("-- A (limit %.2f A for %.1f s)", IntakeJamGuard.JAM_CURRENT_AMPS, IntakeJamGuard.JAM_TIME_S)
                        : String.format("%.2f A (limit %.2f A for %.1f s, over for %.2f s)", intakeJamGuard.getAmps(),
                        IntakeJamGuard.JAM_CURRENT_AMPS, IntakeJamGuard.JAM_TIME_S, intakeJamGuard.getAboveS()));
                telemetry.addData("Indicator light", jamLight ? "ON - intake jammed (RT turns it off)" : beamCounter.lightState);
                telemetry.addData("Transfer current", !TRANSFER_JAM_GUARD_ENABLED ? "jam guard off"
                        : transferJammed ? String.format("JAMMED - transfer OFF (tripped at %.2f A, limit %.2f A) - A / B / RT clears",
                        jamGuard.getTripAmps(), TransferJamGuard.JAM_CURRENT_AMPS)
                        : Double.isNaN(jamGuard.getAmps()) ? String.format("-- A (limit %.2f A)", TransferJamGuard.JAM_CURRENT_AMPS)
                        : String.format("%.2f A (limit %.2f A)", jamGuard.getAmps(), TransferJamGuard.JAM_CURRENT_AMPS));
                telemetry.addData("Transfer", transfer == null ? "MISSING"
                        : String.format("%.2f  %s", transferPower, transferring ? "FEEDING"
                        : pollen.preReversing ? "REVERSE before the gate opens"
                        : shootHeld ? "waiting for gate / wheel / turret"
                        : unjamming ? "REVERSE after release (unjam)"
                        : reverseHeld ? "REVERSE (B held)"
                        : intakeOn && transferJammed ? "OFF - JAMMED (A / B / RT clears)"
                        : intakeOn ? "with intake" : "off"));
                if (beamCountMode || beamBlockedMode) beamCounter.telemetry(worstLoopMs, beamCountMode, beamBlockedMode);
                if (POLLEN_COUNTER_ENABLED) {
                    telemetry.addData("POLLEN count", counter.sensor == null ? "SENSOR MISSING - " + counter.fault
                            : String.format("%d / %d%s", counter.count, POLLEN_FULL_COUNT, counter.count >= POLLEN_FULL_COUNT ? "  FULL" : ""));
                }
                telemetry.addData("Flower ramp", (flowerRampDown ? "DOWN (intake)" : "stowed")
                        + (flowerRamp == null ? " - not configured" : "  " + flowerRamp.status()));
                if (shotHoldActive) telemetry.addData("SHOT HOLD", holdNote);
                aligner.telemetry(telemetry);
                telemetry.addLine("--- DRIVE ---");
                telemetry.addData("Pose", "(%.1f, %.1f) %.0f deg%s", pose.position.x, pose.position.y,
                        Math.toDegrees(pose.heading.toDouble()), guessedPose ? "  (started from the DEFAULT pose)" : "");
                telemetry.addData("FULL SPEED (temporary)", FULL_SPEED);
                telemetry.addData("Precision", gamepad1.left_bumper);
                telemetry.addData("Field centric", MecaTank.FIELD_CENTRIC);
                telemetry.addData("Heading hold", MecaTank.HEADING_HOLD);
                telemetry.addData("Translation hold", MecaTank.TRANSLATION_HOLD);
                mecaTank.smoothDriveTelemetry();
                telemetry.addData("Loop Time Max (ms)", "%.1f", loopMsMax);
                telemetry.update();
                loopMsMax = 0;
                telemetryTimer.reset();
            }
        }

        pollen.stop();
        turret.stop();
        beamCounter.off();
        aligner.close();
        rollers.setPower(0.0);
        if (transfer != null) transfer.setPower(0.0);
    }
}