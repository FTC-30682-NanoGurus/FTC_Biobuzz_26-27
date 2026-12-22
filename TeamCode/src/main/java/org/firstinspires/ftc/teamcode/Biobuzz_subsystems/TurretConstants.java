package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Every tunable number for the BioBuzz auto-aiming turret, in one place.
 *
 * <h2>How to read this file</h2>
 * Each constant carries its UNITS and a one-line "what happens if you change this". Nothing in the
 * turret code may contain a bare number that belongs here - if you find yourself editing a literal
 * inside {@link TurretAimController}, {@link TurretVision} or {@link Turret}, it belongs in this
 * file instead.
 *
 * <h2>Everything marked TODO-MEASURE is currently 0.0 and the turret WILL NOT aim correctly</h2>
 * A 0.0 camera mount pose means "the camera is exactly at robot centre, pointing straight
 * forward, perfectly level". That is never true. Because {@link TurretAimController} back-projects
 * each detection through the camera mount pose into a FIELD coordinate, any error in the mount
 * pose maps one-for-one into target-position error, and then into aim error that grows with
 * range. Measure these carefully - they are the single largest accuracy lever in the whole
 * subsystem.
 *
 * <h2>Coordinate conventions used everywhere in this subsystem</h2>
 * <ul>
 *   <li>ROBOT frame: +x forward, +y LEFT, +z up. Angles CCW-positive, 0 = robot forward.</li>
 *   <li>FIELD frame: whatever RoadRunner's localizer is seeded with. Inches, radians.</li>
 *   <li>CAMERA frame (as the SDK reports it in {@code ftcPose}): +x RIGHT, +y FORWARD,
 *       +z UP. This is NOT the OpenCV optical convention; the conversion happens in exactly two
 *       places, {@link TurretAimController} and {@link TurretAimOverlay}, and is commented there.</li>
 *   <li>TURRET angle: degrees, CCW-positive, 0 = turret pointing along its own mechanical zero
 *       (which is {@link #TURRET_MOUNT_OFFSET_DEG} away from robot forward).</li>
 * </ul>
 *
 * Annotated {@code @Config} so every value here is live-editable from FTC Dashboard while tuning.
 */
@Config
public class TurretConstants {

    private TurretConstants() { } // constants holder - never instantiated

    // =============================================================================================
    // ALLIANCE
    // =============================================================================================

    /**
     * Which alliance we are scoring for this match. Selected by the driver during init and passed
     * into {@link TurretVision#getBestTarget(Alliance)}; it is NOT stored here, because a stale
     * static across opmode runs is exactly how a robot ends up shooting at the wrong hive.
     *
     * The mapping to AprilTag metadata is by NAME PREFIX: BioBuzz cluster names begin with 'R' for
     * red and 'B' for blue. See {@link TurretVision#allianceOf(String)}.
     */
    public enum Alliance {
        RED,
        BLUE
    }

    // =============================================================================================
    // TURRET - MOTOR, TRAVEL, GEOMETRY (used by Turret, the turret teleop and every auto)
    // =============================================================================================

    /** Robot-configuration name of the turret motor. */
    public static String TURRET_MOTOR_NAME = "turret";

    /**
     * Encoder ticks per turn of the MOTOR OUTPUT SHAFT. AndyMark NeverRest 19.2:1 (Orbital 20):
     * 7 pulses x 4 edges = 28 counts per motor revolution x 19.2 = 537.6.
     */
    public static double TURRET_MOTOR_TICKS_PER_REV = 537.6;

    /** Motor turns per turret turn: 64-tooth motor (driving) gear, 220-tooth turret (driven) gear = 3.4375. */
    public static double TURRET_GEAR_RATIO = 220.0 / 64.0;

    /**
     * TURRET ANGLE ENCODER. true = a REV Through Bore Encoder on the 33-tooth IDLER that meshes with
     * the 220-tooth turret gear (reads the turret itself: no gearbox / motor-gear backlash in the
     * reading, ~152 counts per turret degree). false = the turret motor's own encoder (the
     * TURRET_MOTOR_TICKS_PER_REV / TURRET_GEAR_RATIO above). Read at opmode start.
     */
    public static boolean TURRET_USE_THROUGH_BORE = true;
    /**
     * Through Bore counts per turn of the encoder (the idler), as the hub actually counts them.
     * MEASURED 2026-12-20: a 90 deg hand turn read ~45.5 deg at the datasheet 8192, so this encoder
     * gives 4096 here. Check: turn the turret exactly 180 deg in TurretTuningOpMode INIT - if it does
     * not read 180, multiply this by (reading / 180).
     */
    public static double TURRET_THROUGH_BORE_TICKS_PER_REV = 4096.0;   // datasheet 8192 read half
    /** Idler (encoder) turns per turret turn: 220-tooth turret gear / 33-tooth idler = 6.667. */
    public static double TURRET_THROUGH_BORE_GEAR_RATIO = 220.0 / 33.0;
    /**
     * Robot-configuration name of the MOTOR PORT whose encoder input the Through Bore is plugged into.
     * "" = the turret motor's own port (TURRET_MOTOR_NAME) - recommended. Another port works too
     * (its motor is never commanded or reset by the turret; the zero is kept in software). Read at
     * opmode start.
     */
    public static String TURRET_THROUGH_BORE_PORT_NAME = "";

    /**
     * Flip if a POSITIVE power turns the turret CLOCKWISE seen from above (it must turn it to the
     * robot's LEFT, CCW): TurretTuningOpMode, left stick LEFT must turn it LEFT. Flips the MOTOR ONLY
     * (Turret undoes the SDK's encoder flip) - the encoder sign is TURRET_ENCODER_REVERSED. Read at
     * opmode start (restart after changing it).
     */
    public static boolean TURRET_MOTOR_REVERSED = false;

    /**
     * TRAVEL LIMIT, DEGREES each way from forward: the turret runs from -TURRET_LIMIT_DEG (right) to
     * +TURRET_LIMIT_DEG (left). THE ONE PLACE to change the travel - Turret, the turret teleop, the
     * turret auto and the tuning opmode all read it live. Keep it a few degrees short of the hard
     * stops / cable limit.
     */
    public static double TURRET_LIMIT_DEG = 170.0;

    /**
     * Flip ONLY the encoder sign (not the motor) - applies to the Through Bore when it is in use, so
     * CHECK IT AGAIN after fitting the Through Bore. Needed when positive power turns the turret LEFT but
     * the angle goes DOWN (motor wires swapped relative to the encoder) - the turret then runs away
     * from every target. Check by hand in TurretTuningOpMode INIT (turn it left: angle must go UP).
     * Independent of TURRET_MOTOR_REVERSED (which only flips the motor). Read live.
     */
    public static boolean TURRET_ENCODER_REVERSED = false;
    /** Stop the turret (latched) if it runs away from its target - see Turret.update. Keep true. */
    public static boolean TURRET_RUNAWAY_GUARD = true;
    /** ...once the error has grown this much, DEGREES, while pushed toward the target. */
    public static double TURRET_RUNAWAY_DEG = 15.0;
    /** ...and only while it SPEEDS UP away by more than this, DEGREES/SECOND (braking never trips it). */
    public static double TURRET_RUNAWAY_SPEEDUP_DEG_S = 40.0;
    /** A target step bigger than this in one loop, DEGREES, restarts the runaway watch (new target, not a runaway). */
    public static double TURRET_RUNAWAY_TARGET_JUMP_DEG = 3.0;

    /** Past a limit by more than this, DEGREES, the motor is never pushed further out. */
    public static double TURRET_LIMIT_OVERSHOOT_DEG = 3.0;

    /** Within this of a travel limit counts as "at the hard stop", DEGREES (blocks shots). */
    public static double TURRET_HARD_STOP_MARGIN_DEG = 1.0;

    /**
     * 360 TRAVEL (TURRET_LIMIT_DEG 180, cable limited): an aim that has just crossed behind the robot
     * keeps the turret WAITING at the cable limit while it is at most this far past it, DEGREES,
     * instead of swinging the long way round on every wobble across the back (Turret.track).
     */
    public static double TURRET_UNWRAP_HYST_DEG = 50.0;
    /** ...but only while the aim is still moving at least this fast, DEGREES/SECOND (a still aim swings at once). */
    public static double TURRET_WRAP_WAIT_MIN_RATE_DEG_S = 15.0;
    /** ...and never longer than this, SECONDS, then it swings round. */
    public static double TURRET_WRAP_WAIT_MAX_S = 0.6;

    /**
     * Angle from ROBOT FORWARD to the turret's zero, degrees, CCW-positive. The encoder is reset with
     * the turret facing straight forward, so 0. Trim if a centred turret shoots slightly sideways.
     * NOTE: with CAMERA_ON_TURRET and HiveAligner.TURRET_CORRECTION_ENABLED this trim is learned away
     * in the teleop - trim a steady sideways miss with CAMERA_MOUNT_YAW_DEG instead (miss RIGHT = raise it).
     */
    public static double TURRET_MOUNT_OFFSET_DEG = 0.0;

    /**
     * Turret pivot (rotation axis) position from ROBOT CENTRE, INCHES, robot frame (+x forward,
     * +y LEFT). TODO-MEASURE.
     */
    public static double TURRET_PIVOT_X_IN = 1.5;
    public static double TURRET_PIVOT_Y_IN = 0.0;

    /**
     * Sideways offset of the shot line from the pivot, INCHES, + = LEFT of the barrel direction
     * (0 = the ball leaves straight over the pivot). TODO-MEASURE. A miss that grows when close.
     */
    public static double TURRET_SHOT_LATERAL_IN = 0; //2.5

    /** Shooter exit distance from the pivot along the shot, INCHES (only the HIVE distance uses it). */
    public static double TURRET_EXIT_FORWARD_IN = 0.0;

    // ---- position controller (Turret.update) ----------------------------------------------------

    /** Fastest the turret is asked to turn, DEGREES/SECOND (free speed is ~593: 340 rpm / 3.4375). */
    public static double TURRET_MAX_VEL_DEG_S = 400.0; //300 - SAFE START, raise in steps (see TurretTuningOpMode)
    /** Braking it plans with near the target, DEGREES/SECOND^2. Lower = gentler, no overshoot. */
    public static double TURRET_DECEL_DEG_S2 = 1000.0; //900 - SAFE START
    /** Requested speed per degree of error near the target, 1/SECOND. Higher = snappier settle. */
    public static double TURRET_POS_KP = 10.0; //16 - SAFE START
    /** Feedforward power per DEGREE/SECOND (~1 / free speed). TODO-TUNE. */
    public static double TURRET_KV = 0.0019;
    /** Power per DEGREE/SECOND of speed error. TODO-TUNE: raise until it tracks, lower if it buzzes. */
    public static double TURRET_KVEL = 0.0; //0.002, 0.003 - SAFE START: speed feedback off (it caused the fast chatter)
    /** Power to overcome friction whenever it is asked to move. TODO-TUNE: just below what starts it moving. */
    public static double TURRET_KS = 0.055;
    /**
     * BRAKING power per DEGREE/SECOND the turret is moving FASTER than the planned slow-down
     * (TURRET_DECEL_DEG_S2): only ever pushes against the motion, never drives it, so it stops the
     * overshoot without the back-and-forth TURRET_KVEL caused. Raise if it still overshoots; lower if
     * it stops jerkily or short. 0 = off (coasts to a stop). Read live.
     */
    public static double TURRET_BRAKE_KVEL = 0.0015;
    /** Hard cap on turret motor power, also for the left-stick manual mode. SAFE START 0.35, raise last. */
    public static double TURRET_MAX_POWER = 0.8; //1.0
    /** Errors below this are left alone, DEGREES (no buzzing). */
    public static double TURRET_DEADBAND_DEG = 0.75; //0.4 - SAFE START (gear backlash) 0.75
    /**
     * ANTI-BUZZ 1 - settle hysteresis: once a STILL target is reached (inside TURRET_DEADBAND_DEG) the
     * motor is braked at 0 until the error grows past this, DEGREES. Buzz still there -> raise it
     * (keep it below AIM_READY_TOLERANCE_DEG). Holds sloppy -> lower it.
     */
    public static double TURRET_HOLD_REENGAGE_DEG = 1.5;
    /** A target turning slower than this counts as STILL for the anti-buzz features, DEGREES/SECOND. */
    public static double TURRET_HOLD_STILL_RATE_DEG_S = 5.0;
    /**
     * HOLD PRELOAD, once settled on a still target: power = TURRET_HOLD_KP_POWER x error (DEGREES),
     * capped at TURRET_HOLD_MAX_POWER. Keeps the gears pressed toward the target so the turret does
     * not spring back through the slack after it stops. Keep the cap BELOW TURRET_KS (it must not move
     * the turret on its own - that is what TURRET_HOLD_REENGAGE_DEG is for). 0 = power 0 when settled.
     */
    public static double TURRET_HOLD_KP_POWER = 0.03;
    public static double TURRET_HOLD_MAX_POWER = 0.04;
    /**
     * ANTI-BUZZ 2 - kS taper: near a still target the friction power TURRET_KS is scaled by
     * error / this, DEGREES (full kS beyond it), never below TURRET_KS_TAPER_MIN x kS. 0 = off.
     * Stops short of the target and won't creep in -> raise TURRET_KS_TAPER_MIN or lower this.
     */
    public static double TURRET_KS_TAPER_DEG = 3.0;
    public static double TURRET_KS_TAPER_MIN = 0.25;
    /** On target also needs the turret moving within this of the target's own rate, DEGREES/SECOND. */
    public static double TURRET_ON_TARGET_MAX_RATE_DEG_S = 30.0;

    // ---- chassis assist (target outside the turret's travel) ------------------------------------

    /**
     * The chassis turns (teleop, RT held, not shoot-on-the-move) when the turret target is outside
     * the travel - with the 360 travel only while the turret waits at the cable limit - until the
     * target is this far back inside it, DEGREES.
     */
    public static double TURRET_CHASSIS_ASSIST_MARGIN_DEG = 5.0;
    /** Chassis turn rate per radian of excess, rad/s per rad, and its cap, rad/s. */
    public static double TURRET_CHASSIS_ASSIST_KP = 5.0;
    public static double TURRET_CHASSIS_ASSIST_MAX = 3.0;

    // =============================================================================================
    // CAMERA - HARDWARE AND STREAM
    // =============================================================================================

    /**
     * Robot-configuration name of the Logitech C920.
     *
     * RESOLVED from existing code, not invented: every webcam lookup in this repository resolves to
     * "Webcam 1" - {@code Camera}, {@code YellowSampleCamera} and {@code PollenCamera} all go
     * through {@code RobotConstants.camera}, and {@code DecodeCAM} and {@code AprilTagLocalization}
     * hard-code the same literal. Referencing the shared field rather than copying the literal
     * means renaming the webcam in one place renames it for the turret too.
     *
     * Only change this if the turret gets its OWN second webcam, which would need a distinct name
     * in the Driver Station configuration.
     */
    public static String WEBCAM_NAME = RobotConstants.camera;

    /**
     * Stream resolution, pixels. 640x480 is deliberate: the SDK ships a built-in C920 calibration
     * at exactly this resolution, so the pose solver is accurate out of the box.
     * CHANGE THIS and you lose the built-in calibration - the intrinsics below would then be wrong
     * and every range/bearing would be biased.
     */
    public static int STREAM_WIDTH = 640;
    public static int STREAM_HEIGHT = 480;

    /** Target stream rate, frames/second. 30 is the C920's native rate at 640x480. */
    public static int STREAM_FPS = 30;

    // ---- Lens intrinsics -------------------------------------------------------------------------

    /**
     * Focal lengths and principal point, PIXELS, for the C920 at 640x480.
     * These are the SDK's own built-in C920 values, set explicitly as documentation and as
     * insurance against the built-in calibration being missed (for example if the camera enumerates
     * under a name the SDK does not recognise).
     * CHANGE THESE and every range and bearing the tag processor reports changes - only replace
     * them with values from a real calibration of YOUR camera at THIS resolution.
     */
    public static double CAMERA_FX = 622.001;
    public static double CAMERA_FY = 622.001;
    public static double CAMERA_CX = 319.803;
    public static double CAMERA_CY = 241.251;

    // ---- AprilTag decode ------------------------------------------------------------------------

    /** AprilTag physical edge length, METRES. 3.25 in = 0.08255 m. Wrong size = wrong range. */
    public static double TAG_SIZE_METERS = 0.08255;

    /** Same tag size in INCHES, for telemetry and sanity checks only. */
    public static double TAG_SIZE_INCHES = 3.25;

    /**
     * Detector decimation, unitless. 2 = decode on a half-scale image.
     * Higher = faster and longer range is lost; lower = slower but detects smaller/further tags.
     * CHANGE THIS and both frame rate and maximum detection range move together.
     */
    public static int APRILTAG_DECIMATION = 2;

    // ---- Exposure and gain ----------------------------------------------------------------------

    /**
     * Whether to take manual control of exposure/gain. Auto-exposure re-hunts whenever a bright
     * robot drives past, which blurs tags mid-match.
     * CHANGE THIS to false and the camera will drift under match lighting.
     */
    public static boolean MANUAL_EXPOSURE = true;

    /**
     * Manual exposure, MILLISECONDS. Start at 3; the useful sweep is 1-6.
     * Short exposure freezes motion blur so tags still decode while the robot drives; the light it
     * gives up is bought back with maximum gain below. This is the standard FTC
     * minimize-exposure / maximize-gain technique.
     * TODO-TUNE: run {@link org.firstinspires.ftc.teamcode.opmodes.testing_opmodes.TurretTuningOpMode}
     * under real field lighting and keep the SHORTEST exposure that still decodes reliably.
     * CHANGE THIS lower and tags stop decoding in dim light; higher and they smear while moving.
     */
    public static int EXPOSURE_MS = 3;

    /** Lower / upper bound of the sweep the tuning opmode walks, milliseconds. */
    public static int EXPOSURE_SWEEP_MIN_MS = 1;
    public static int EXPOSURE_SWEEP_MAX_MS = 6;

    /**
     * Sensor gain, raw sensor units. -1 means "ask the camera for {@code getMaxGain()} and use
     * that", which is what pairs with the very short exposure above.
     * CHANGE THIS to a fixed number only if maximum gain proves too noisy for the decoder.
     */
    public static int GAIN = -1;

    /**
     * Lock focus and white balance to fixed values when the camera supports those controls.
     * Both hunt mid-match if left automatic, and a re-focus event drops several frames.
     * CHANGE THIS to false only if a control is unsupported and the log is noisy about it.
     */
    public static boolean LOCK_FOCUS = true;
    public static boolean LOCK_WHITE_BALANCE = true;

    /** Fixed white-balance colour temperature, KELVIN, used when {@link #LOCK_WHITE_BALANCE}. */
    public static int WHITE_BALANCE_TEMPERATURE_K = 4000;

    // ---- Camera mount pose (ACCURACY CRITICAL) ---------------------------------------------------

    /**
     * Camera position relative to ROBOT CENTRE, INCHES, in the robot frame
     * (+x forward, +y LEFT, +z up).
     *
     * TODO-MEASURE - ACCURACY CRITICAL. {@link TurretAimController} transforms every detection
     * from the camera frame through this mount pose into a field coordinate, so an error here is
     * added directly to the estimated target position. Measure to the LENS, not the housing, with
     * a tape measure and a square. An inch of error here is an inch of error in the target
     * estimate at every range.
     */
    /**
     * CAMERA ON THE TURRET (true): the C920 turns with the turret. Every frame is then placed using
     * the turret angle at the moment it was taken, with the camera's position given from the TURRET
     * PIVOT (TURRET_CAMERA_FORWARD_IN / TURRET_CAMERA_LEFT_IN below) and CAMERA_MOUNT_YAW_DEG measured
     * from the BARREL. false = the old chassis camera (CAMERA_OFFSET_X/Y_IN from robot centre,
     * yaw from robot forward). Used by the turret teleop and every HIVE auto. Read live.
     */
    public static boolean CAMERA_ON_TURRET = true;
    /**
     * Turret camera LENS position from the turret's ROTATION AXIS, INCHES, measured with the turret
     * pointing straight forward: + forward (along the barrel), + LEFT. TODO-MEASURE (placeholders:
     * on the axis). An inch wrong here is about an inch wrong in every camera position fix.
     */
    public static double TURRET_CAMERA_FORWARD_IN = -5.6;
    public static double TURRET_CAMERA_LEFT_IN = 0.0;
    /** CHASSIS camera only (CAMERA_ON_TURRET false): lens from robot centre, forward / left. Z = lens height (both mounts). */
    public static double CAMERA_OFFSET_X_IN = -7.0;
    public static double CAMERA_OFFSET_Y_IN = -0.8;
    public static double CAMERA_OFFSET_Z_IN = 15.8;

    /**
     * Camera mount orientation relative to robot forward, DEGREES.
     * YAW is CCW-positive about the robot's up axis (camera turned to the LEFT is positive).
     * PITCH is positive when the camera is tilted UP.
     * ROLL is positive when the camera is rotated clockwise as seen from behind it.
     *
     * TODO-MEASURE - ACCURACY CRITICAL, and yaw most of all. Yaw error rotates the entire target
     * estimate about the robot, so at 96 in a 2-degree yaw error is roughly 3.4 in of lateral
     * target error and the shot misses. Pitch matters because it tilts the forward axis into the
     * vertical one, shortening the computed ground range.
     */
    // CAMERA_ON_TURRET: YAW = degrees the camera points LEFT of the BARREL (0 = straight along it),
    // PITCH = tilt up from level, ROLL = image rotation, CAMERA_OFFSET_Z_IN = lens height above the
    // tiles. TODO-MEASURE all of them after moving the camera (the pitch is the old chassis guess).
    public static double CAMERA_MOUNT_YAW_DEG = 0.0;
    public static double CAMERA_MOUNT_PITCH_DEG = 65.645; //115.355
    public static double CAMERA_MOUNT_ROLL_DEG = 0.0;

    // =============================================================================================
    // TARGET SELECTION GATES
    // =============================================================================================

    /**
     * Minimum fraction of a cluster's four tags that must be visible before the cluster is
     * accepted, PERCENT (0-100).
     * A cluster seen at 25% is one tag - its pose solution is noisy and its roll is unreliable.
     * CHANGE THIS higher for fewer, better detections; lower to keep aiming through occlusion at
     * the cost of accepting worse pose data.
     */
    public static double MIN_PERCENT_CLUSTER_FOUND = 30.0;

    /**
     * A CELL is scorable (its opening faces up) iff {@code abs(ftcPose.roll) <} this, DEGREES.
     * 90 is the geometric definition of "opening still faces up" and should not need changing.
     * CHANGE THIS and the robot will start accepting flipped, unscorable cells.
     */
    public static double SCORABLE_MAX_ROLL_DEG = 90.0;

    /**
     * How close to the +-90-degree flip point counts as TRANSITIONING (mid-tip), DEGREES.
     * While transitioning, the target estimate is FROZEN and firing is blocked, because the hive
     * is rotating and both its roll and its pose solution are momentarily meaningless.
     * CHANGE THIS wider to hold fire more conservatively around a tip; narrower to resume
     * shooting sooner at the risk of firing into a closing cell.
     */
    public static double TRANSITION_ROLL_MARGIN_DEG = 20.0;

    /**
     * Drop in cluster coverage between consecutive frames that also signals a tip, PERCENT points.
     * A hive rotating away sheds visible tags fast; a simple occlusion usually does not.
     * CHANGE THIS lower and ordinary occlusions will be misread as tips (the robot holds fire more).
     */
    public static double TRANSITION_COVERAGE_DROP_PCT = 25.0;

    // =============================================================================================
    // TARGET FIELD-COORDINATE ESTIMATE AND FILTERING
    // =============================================================================================

    /**
     * Low-pass factor for the target field-coordinate estimate, unitless 0..1.
     * new_estimate = ALPHA * measurement + (1 - ALPHA) * old_estimate.
     * The CELL opening is quasi-static between tips, so heavy smoothing is free accuracy: it
     * averages down the noisy monocular RANGE axis, which is where nearly all the error lives.
     * CHANGE THIS higher to react faster to a genuinely moved target; lower for a steadier
     * estimate that lags a real move.
     */
    public static double TARGET_ESTIMATE_ALPHA = 0.15;

    /**
     * Innovation gate, INCHES. A new measurement further than this from the current estimate is
     * NOT smoothed in - the estimate is reset to it and marked fresh.
     * This is what makes a hive tip (or a switch to a different scorable CELL) snap instead of
     * sliding the estimate across the field through empty space.
     * CHANGE THIS lower and ordinary range noise will keep resetting the filter; higher and a real
     * target change will be smoothed through, aiming at a point between two cells.
     */
    public static double TARGET_INNOVATION_GATE_IN = 18.0;

    /**
     * How long a target estimate stays usable after its last update, SECONDS.
     * Past this the estimate is stale: aiming continues on it but {@link TurretAimController}
     * reports the age so telemetry and firing decisions can see it.
     * CHANGE THIS longer to coast further through occlusion; shorter to distrust old data sooner.
     */
    public static double TARGET_ESTIMATE_MAX_AGE_S = 3.0;

    /**
     * Pose history ring buffer, SAMPLES. At a ~50 Hz loop, 64 samples is ~1.3 s of history.
     * This buffer exists so a detection can be paired with the robot pose at the frame's CAPTURE
     * time rather than the current pose. Without it, robot motion during camera latency smears the
     * computed target coordinate: at 30 in/s and 80 ms of latency that is 2.4 in of pure error.
     * CHANGE THIS larger only if the loop runs fast enough that 64 samples no longer covers the
     * camera latency.
     */
    public static int POSE_HISTORY_SIZE = 64;

    /**
     * Oldest pose sample the history will match against, SECONDS. A detection whose capture
     * timestamp is older than this is treated as un-matchable and the current pose is used, with
     * the sample flagged in telemetry.
     */
    public static double POSE_HISTORY_MAX_LOOKBACK_S = 0.5;

    // ---- HIVE TARGET COORDINATES (CONFIRMED - each alliance has TWO hives) ----------------------

    /**
     * Which of an alliance's two hives a target is. Named from the RED ALLIANCE PERSPECTIVE, the
     * same convention the coordinates below are given in, so LEFT and RIGHT mean the same physical
     * direction regardless of which alliance is being aimed at.
     */
    public enum HiveSide {
        LEFT,
        RIGHT
    }

    /**
     * Field coordinates of the four HIVE CELL opening centres, INCHES, in the standard
     * RoadRunner/MeepMeep field frame, given from the red-alliance perspective.
     *
     * These are CONFIRMED opening-centre positions, not rough seeds. That changes how the aim
     * controller treats them: the blind feedforward is now trustworthy on its own, so the turret
     * points accurately at a hive from odometry alone before the camera has ever seen it, and it
     * keeps pointing accurately straight through a long occlusion. Vision's job is reduced from
     * "find the target" to "correct the last degree or two", which is what it is actually good at.
     *
     * The two hives of one alliance sit roughly 24 in apart, both near the field centreline. That
     * is close enough that they are easy to confuse and far enough that shooting at the wrong one
     * misses completely, which is why the controller keeps a SEPARATE estimate for each and picks
     * between them explicitly rather than averaging.
     */
    public static double RED_RIGHT_X_IN  =  12.232;
    public static double RED_RIGHT_Y_IN  = -19.277;
    public static double RED_LEFT_X_IN   = -10.998;
    public static double RED_LEFT_Y_IN   = -19.297;
    // BLUE (checked on the field 2026-12-16): LEFT = tags 42-45 at x > 0, RIGHT = tags 38-41 at x < 0
    // (red turned 180 degrees; LEFT/RIGHT = blue drivers' left/right). Was swapped before.
    public static double BLUE_LEFT_X_IN  = 13.268; //-12.248
    public static double BLUE_LEFT_Y_IN  =  19.277;
    public static double BLUE_RIGHT_X_IN =  -12.248; //13.268
    public static double BLUE_RIGHT_Y_IN =  19.277;

    /**
     * Height of the CELL opening above the field, INCHES.
     *
     * Used for the LAUNCH ARC only, never for azimuth. This turret rotates in one axis, so the
     * height cannot change where it points; it changes how hard the ball has to be thrown, which
     * is what {@link LaunchVelocityTable} encodes. It is here so the arc maths has a single source
     * when someone adds a hood or a variable-angle shooter.
     */
    public static double TARGET_OPENING_HEIGHT_IN = 21.5;

    // ---- Cluster name -> hive mapping (TO FILL) --------------------------------------------------

    /**
     * Maps the AprilTag cluster name the SDK reports onto which hive it is.
     *
     * TODO-FILL - ALL FOUR ARE EMPTY. Run
     * {@link org.firstinspires.ftc.teamcode.opmodes.testing_opmodes.TurretTuningOpMode}, point the
     * camera at each hive in turn, read the cluster name it prints, and paste the exact strings
     * here. Expect something like "RED SCORING" / "RED AUDIENCE", but do NOT guess - the SDK's
     * spelling is what has to match, and it is compared case-insensitively but otherwise exactly.
     *
     * While these are empty the controller still works: it falls back to associating each detection
     * with whichever hive estimate it lands nearest to, which is reliable because the two hives are
     * about 24 in apart and the estimates start seeded at the confirmed coordinates above. Filling
     * these in makes the association exact instead of geometric, which matters most when the robot
     * is far away and the range noise is comparable to the hive spacing.
     */
    public static String RED_RIGHT_CLUSTER_NAME  = "";   // TODO-FILL e.g. "RED SCORING"
    public static String RED_LEFT_CLUSTER_NAME   = "";   // TODO-FILL e.g. "RED AUDIENCE"
    public static String BLUE_LEFT_CLUSTER_NAME  = "";   // TODO-FILL e.g. "BLUE AUDIENCE"
    public static String BLUE_RIGHT_CLUSTER_NAME = "";   // TODO-FILL e.g. "BLUE SCORING"

    // ---- Choosing between an alliance's two hives -------------------------------------------------

    /**
     * How much closer the other hive has to be before the turret will switch to it, INCHES.
     *
     * This is hysteresis, and without it the robot parked equidistant between two hives 24 in apart
     * would flip the turret back and forth every time range noise moved the estimate by an inch.
     * Each switch costs a servo sweep and a re-spin-up, so the cost of dithering is far higher than
     * the cost of shooting at the slightly-further hive.
     *
     * CHANGE THIS larger to commit harder to the current hive; smaller to follow the nearest one
     * more eagerly at the risk of dithering near the midpoint.
     */
    public static double HIVE_SWITCH_HYSTERESIS_IN = 8.0;

    /**
     * How long a hive must have been the better choice before the switch actually happens, SECONDS.
     * Works with the distance hysteresis above: the challenger has to be both clearly closer AND
     * consistently closer, so a single bad frame cannot move the turret.
     */
    public static double HIVE_SWITCH_DWELL_S = 0.35;

    // ---- Coarse field-half fallback --------------------------------------------------------------

    /**
     * Field-half boundary, INCHES, compared against the robot's odometry X.
     *
     * COARSE LAST RESORT ONLY, and now less useful than it ever was. Both of an alliance's hives
     * sit near the field centreline about 24 in apart, so which half of the field the ROBOT is
     * standing in says almost nothing about which hive to shoot at. It survives only to give a
     * mis-configured opmode - one that reached start() with no alliance selected at all - something
     * visible to do rather than nothing.
     *
     * The real selectors, in order, are: the alliance prefix on the cluster metadata name, then the
     * name-to-hive mapping above, then nearest-scorable-hive with hysteresis. See
     * {@link TurretAimController#chooseActiveHive}.
     *
     * Left at 0.0, which is the field centerline in the RoadRunner field frame.
     * TODO-CONFIRM: confirm which axis (x or y) the field-half split uses for this field. The
     * comparison in {@link TurretAimController} currently tests the robot's X against this value;
     * if BioBuzz splits the field along Y instead, that comparison has to change with this comment.
     */
    public static double FIELD_HALF_BOUNDARY_IN = 0.0;

    /**
     * When the robot's X is GREATER than {@link #FIELD_HALF_BOUNDARY_IN}, which alliance's target
     * does that half hold? TODO-CONFIRM against the real field layout.
     */
    public static Alliance FIELD_HALF_POSITIVE_SIDE_ALLIANCE = Alliance.RED;

    // =============================================================================================
    // AIM CONTROL GAINS
    // =============================================================================================

    /**
     * Aim deadband, DEGREES. Inside this the turret is not re-commanded at all.
     * Servos buzz and draw current when fed a stream of sub-degree corrections; this stops that.
     * CHANGE THIS larger for a quieter, cooler turret that aims slightly less precisely.
     */
    public static double AIM_DEADBAND_DEG = 0.5;

    /**
     * Aim error below which {@link TurretAimController#readyToFire()} may return true, DEGREES.
     * This is the accuracy gate on the shot. It should be tighter than the angular half-width of
     * the CELL opening at your maximum shooting range.
     * CHANGE THIS tighter for better shots that take longer to line up; looser to fire sooner and
     * miss more.
     */
    public static double AIM_READY_TOLERANCE_DEG = 2.0;

    /**
     * Open-loop bearing trim gain, unitless. Fraction of the live camera bearing error folded into
     * the command each loop when there is NO encoder.
     * CHANGE THIS higher for faster convergence onto the live bearing and more overshoot/hunting;
     * lower for a lazier, steadier trim.
     */
    public static double BEARING_TRIM_GAIN = 0.35;

    /**
     * Maximum correction the live-bearing trim may add on top of the odometry-geometry command,
     * DEGREES. This cap is what stops one bad frame from swinging the turret across the field.
     * CHANGE THIS larger to let vision override geometry more aggressively.
     */
    public static double BEARING_TRIM_MAX_DEG = 15.0;

    /**
     * Low-pass factor on the trim itself, unitless 0..1. Smooths frame-to-frame bearing noise.
     * CHANGE THIS higher to follow the camera more closely and jitter more.
     */
    public static double BEARING_TRIM_ALPHA = 0.3;

    /**
     * Closed-loop (encoder present) PID gains on turret angle error.
     * Units: output DEGREES of correction per degree of error (P), per degree-second (I), and per
     * degree/second (D).
     * TODO-TUNE on the real turret, and only once the encoder is installed and zeroed.
     * CHANGE P too high and the turret oscillates around the target; too low and it never closes
     * the last degree.
     */
    public static double TURRET_KP = 0.6;
    public static double TURRET_KI = 0.0;
    public static double TURRET_KD = 0.02;

    /** Clamp on the integral term's contribution, DEGREES. Prevents wind-up against a hard stop. */
    public static double TURRET_MAX_I_DEG = 5.0;

    /**
     * Maximum age of a detection before its live bearing is no longer trusted for trimming,
     * SECONDS. Past this the controller flies on the field-coordinate estimate alone.
     * CHANGE THIS longer and stale bearings will be applied as if fresh.
     */
    public static double BEARING_MAX_LATENCY_S = 0.25;

    /**
     * LEGACY - only TurretAimController (TurretDriveShootTeleOp) reads it. BiobuzzTurretTeleOp uses
     * ShootOnTheMove (time-of-flight table, iterated virtual target) instead.
     * Projectile flight time used to LEAD the shot while the robot is moving, SECONDS.
     * 0.0 disables lead entirely, which is correct until it is measured.
     * TODO-MEASURE (optional/advanced): time a shot from release to arrival at a mid-range target.
     * CHANGE THIS non-zero and the turret aims where the target will be relative to the moving
     * robot - only helpful once it is measured, actively harmful if guessed.
     */
    public static double PROJECTILE_FLIGHT_TIME_S = 0.0; // Required for moving while shooting

    // =============================================================================================
    // INTAKE
    // =============================================================================================

    /**
     * Robot-configuration name of the intake roller motor.
     *
     * RESOLVED from existing code, not invented: this season's own {@code Biobuzz_subsystems.Intake2_0}
     * already builds its roller motor from {@code BiobuzzRobotConstants.rollers}, which is
     * "rollers". Referencing the shared field keeps the turret subsystem and Intake2_0 pointed at
     * the same physical motor.
     *
     * Note this is NOT the old DECODE/Into-the-Deep {@code RobotConstants.intakeMotor}
     * ("intake_motor"), which belongs to a different season's mechanism.
     */
    public static String INTAKE_MOTOR_NAME = BiobuzzRobotConstants.rollers;

    /** Set true if the intake motor spins the wrong way when {@link Intake#start()} is called. */
    public static boolean INTAKE_MOTOR_REVERSED = false;

    /**
     * Intake power while collecting, unitless -1..1.
     * CHANGE THIS higher to grab harder and jam more; lower to be gentler and miss pickups.
     */
    public static double INTAKE_POWER = 1.0;

    /**
     * Intake power while ejecting, unitless -1..1. Negative runs the rollers backwards.
     * CHANGE THIS more negative to clear jams faster.
     */
    public static double INTAKE_REVERSE_POWER = -0.7;

    // =============================================================================================
    // LAUNCHER / FLYWHEEL
    // =============================================================================================

    /**
     * Robot-configuration name of the flywheel motor, driven through the existing
     * {@code NGMotor} wrapper.
     * TODO-FILL: real config name.
     */
    public static String LAUNCHER_MOTOR_NAME = "flywheel_motor";

    /** Set true if the flywheel spins backwards on the first spin-up. */
    public static boolean LAUNCHER_MOTOR_REVERSED = false;

    /**
     * Velocity band inside which {@link Launcher#isAtVelocity()} reports true, TICKS/SECOND.
     * This is the "spun up" gate - firing below it throws short.
     * CHANGE THIS tighter for more consistent shots that take longer to green-light; looser to
     * fire sooner with more velocity scatter.
     */
    public static double LAUNCHER_VELOCITY_TOLERANCE_TPS = 50.0;

    /**
     * Flywheel PIDF coefficients. LIVE - these are pushed into NGMotor by
     * {@link Launcher#applyFlywheelPIDF()}, which runs at {@link Launcher#init()} and hits BOTH of
     * NGMotor's entry points: {@code setPIDF(P, I, D, F)} for its position loop and
     * {@code setCustomVelocityPID(target, P, I, D, F)} for the flywheel velocity loop the launcher
     * actually runs. Never set on a raw DcMotorEx and never re-implemented - NGMotor owns the loop.
     *
     * Units are NGMotor's, whose velocity loop produces a motor POWER in -1..1 from an error in
     * TICKS/SECOND: P is power per (tick/second) of error, I is power per (tick-second), D is power
     * per (tick/second-squared), and F multiplies the TARGET velocity as a feedforward, so it is
     * also power per (tick/second).
     *
     * CAVEAT ON P: {@code NGMotor.updateFlywheels()} gain-schedules its proportional term between
     * its own internal {@code kP_Recovery} and {@code kP_Stable} fields rather than reading the P
     * passed in. I, D and F are read normally. P is still wired through both entry points, but
     * changing it will not move the flywheel's proportional response until NGMotor is edited. See
     * the class javadoc on {@link Launcher} before changing that.
     *
     * TODO-TUNE on the real shooter. A useful starting point already exists in this repository:
     * {@code Biobuzz_subsystems/Intake2_0.java:88} runs its flywheels at
     * {@code setCustomVelocityPID(vel, 0.0085, 0.015, 0.0001, 0.000426)}. If the turret shoots
     * through that same flywheel, those four numbers are a far better start than zeros.
     */
    public static double FLYWHEEL_P = 0.0;
    public static double FLYWHEEL_I = 0.0;
    public static double FLYWHEEL_D = 0.0;
    public static double FLYWHEEL_F = 0.0;

    // ---- Feeder / indexer ------------------------------------------------------------------------

    /**
     * Whether a feeder/indexer actuator exists to push one ball into the flywheel.
     * TODO-CONFIRM: this whole feeder block is an ASSUMPTION. If there is no feeder servo, leave
     * this false and {@link Launcher#feedOne()} becomes a safe no-op rather than a crash.
     */
    public static boolean FEEDER_PRESENT = false;

    /** Robot-configuration name of the feeder servo. TODO-FILL if a feeder exists. */
    public static String FEEDER_SERVO_NAME = "feeder_servo";

    /** Feeder servo position while holding a ball back, unitless 0..1. TODO-MEASURE. */
    public static double FEEDER_HOLD_POSITION = 0.0;

    /** Feeder servo position at the end of a feed stroke, unitless 0..1. TODO-MEASURE. */
    public static double FEEDER_FEED_POSITION = 0.5;

    /**
     * How long the feeder stays at the feed position before returning, SECONDS.
     * CHANGE THIS shorter and the ball may not clear; longer and the feeder blocks the next shot.
     */
    public static double FEEDER_STROKE_TIME_S = 0.25;
}
