package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import static org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive.PARAMS;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Chassis auto-align onto OUR alliance's up HIVE CELL, for TeleOp. The fusion is the one
 * BiobuzzHiveAutoAlignTest proved out, packaged so any TeleOp can use it:
 * <ul>
 *   <li><b>Odometry runs the heading loop.</b> The heading to aim at is recomputed every loop from
 *       the dead-wheel pose, so it is smooth, has no camera latency and keeps working when the
 *       tags are blocked.</li>
 *   <li><b>The camera only measures where each CELL is</b>, in the odometry frame, through the pose
 *       the robot had when the frame was captured (pose history), into a per-CELL 2-D Kalman filter
 *       with a long range / thin bearing uncertainty and a chi-squared outlier gate.</li>
 *   <li><b>Vision never touches odometry.</b> Only the target estimate moves, so camera noise cannot
 *       reach the pose, and the pose (which is noise-free) is what averages the camera noise out.</li>
 * </ul>
 * Added here so the aim can never jump:
 * <ul>
 *   <li>The controller does not aim at the Kalman estimate directly but at an aim point that
 *       follows it at no more than {@link #AIM_POINT_SLEW_IN_S}, so a vision correction (or a
 *       filter re-acquire) blends in over a few hundred ms instead of stepping the setpoint.</li>
 *   <li>The turn-rate command is acceleration-limited ({@link #MAX_TURN_ACCEL}) and starts from the
 *       robot's measured yaw rate on engage, so engaging, retargeting or a large error never kicks.</li>
 *   <li>The target CELL is picked once on engage and only changes on a confirmed tip, and never
 *       while a shot is feeding.</li>
 * </ul>
 * Only our alliance's eight tag IDs are ever used (RED 30-37, BLUE 38-45); the other alliance's are
 * dropped before any maths. Camera mount, intrinsics and surveyed CELL coordinates come from
 * {@link TurretConstants}, like BiobuzzHiveAutoAlignTest, so one calibration serves both.
 */
@Config
public class HiveAligner {

    // ---- shooter geometry (chassis aim, BiobuzzPollenTeleOp / BiobuzzShooterTeleOp) ------------
    // Turret robot: the shooter faces FORWARD when the turret is centred (the turret teleop aims the
    // TURRET instead, with Turret's geometry and turretAimPoint below). The camera is on the chassis
    // facing forward (TurretConstants.CAMERA_MOUNT_YAW_DEG = 0).
    /** Shot direction relative to robot forward, DEGREES, + = left. 0 = straight out of the front. */
    public static double LAUNCHER_YAW_DEG = 0.0;
    /** Exit's sideways offset from robot centre, INCHES, + = LEFT (0 = on the centre line). */
    public static double LAUNCHER_OFFSET_Y_IN = 0.0;
    /** Exit's offset from robot centre along the robot, INCHES, + = forward (no effect on a front shot's aim). */
    public static double POLLEN_LAUNCHER_OFFSET_X_IN = 0.0;
    public static double NECTAR_LAUNCHER_OFFSET_X_IN = 0.0;

    /** Which shooter the aim lines up. */
    public enum Launcher { POLLEN, NECTAR, BOTH }

    // ---- target choice by field half and camera re-localization -----------------------------
    /**
     * With a FIELD pose (setFieldReferenced): aim at our CELL on the robot's own half of the field
     * (same sign of x as the robot), whether it is up or down - shots across the HIVE are not
     * possible, so the driver crosses over. Crossing the centre line re-picks (never mid-volley).
     * false = the old choice: the CELL seen up, else the nearest one not seen down.
     */
    public static boolean SIDE_TARGETING = true;
    /**
     * Correct the robot's x/y from the camera WHENEVER it sees our tags well: once a CELL has been
     * tracked for RELOCALIZE_MIN_FRAMES frames (all 4 tags, or a partial view whose per-tag offsets
     * are already learned) and its estimate is within RELOCALIZE_MAX_SIGMA_IN, a difference from its
     * surveyed position of more than RELOCALIZE_THRESHOLD_IN moves the robot pose by that difference
     * (heading is left to the IMU). Then odometry carries on from the corrected pose, and the next
     * fix can come RELOCALIZE_MIN_FRAMES frames later while the tags stay in view. After a default
     * (guessed) start pose the first fix is taken whatever its size. Never while shooting.
     */
    public static boolean RELOCALIZE_ENABLED = true;
    /**
     * After the first fix, the camera only moves the pose when odometry is off by MORE than this,
     * INCHES - small differences (mostly camera noise) are ignored and odometry is trusted, so the
     * turret aim does not keep shifting. A big error (a hit, wheel slip) is still corrected.
     */
    public static double RELOCALIZE_THRESHOLD_IN = 8.0;   // was 1.0
    /** true = the camera corrects the pose ONCE (its first fix) and never again; odometry only after that. */
    public static boolean RELOCALIZE_ONCE = false;
    public static double RELOCALIZE_MAX_SIGMA_IN = 2.0;
    public static int RELOCALIZE_MIN_FRAMES = 2;
    /** Aim point minus tag-cluster centre, INCHES, away from the HIVE centre / toward our wall. */
    public static double AIM_OFFSET_OUTWARD_IN = 0.0;
    public static double AIM_OFFSET_TOWARD_ALLIANCE_IN = 0.0;

    // ---- heading control -------------------------------------------------------------------
    /**
     * Turn rate per rad of error near the target, rad/s per rad. Higher = snappier final settle;
     * too high and it buzzes or overshoots by a degree or two.
     */
    public static double HEADING_KP = 5.2;
    public static double HEADING_DEADBAND_DEG = 0.3;
    /** Top turn speed, rad/s. The drive tops out around 4.6 rad/s, so this is close to flat out. */
    public static double MAX_TURN_RATE = 6.0;
    /** How fast the turn may SPEED UP, rad/s^2: no kick on engage or retarget. Slowing down is not limited by this. */
    public static double MAX_TURN_ACCEL = 20.0;
    /**
     * Braking the aim plans on, rad/s^2: the turn is slowed so it could stop in the error left at
     * this deceleration. This is what stops the overshoot. Lower it if big turns still overshoot;
     * raise it (never past what the robot can really brake, ~9) to finish big turns sooner.
     */
    public static double TURN_DECEL = 4.0;
    /**
     * How far ahead the aim looks, SECONDS: the error is judged where the robot WILL be after the
     * drive's response lag, at its measured turn rate. Raise it if it still swings past the target
     * and comes back; lower it if it creeps in slowly at the end.
     */
    public static double TURN_LEAD_S = 0.17;
    /**
     * Slow-loop protection. A long loop is extra delay in the aim, and delay is what turns a
     * correct gain into back-and-forth. The effective gain is capped at LOOP_GAIN_LIMIT / loop time
     * and the braking at LOOP_DECEL_LIMIT / loop time (both no change below a 40 ms loop), and one
     * loop time is added to the look-ahead. Telemetry shows the loop time and the gains in use.
     */
    public static double LOOP_GAIN_LIMIT = 0.24;
    public static double LOOP_DECEL_LIMIT = 0.12;
    /** How fast the aim point may follow the target estimate, in/s: vision corrections blend in. */
    public static double AIM_POINT_SLEW_IN_S = 6.0;
    public static boolean TURN_FEEDFORWARD = true;
    /** |error| below this counts as ON TARGET, DEGREES. */
    public static double ON_TARGET_DEG = 1.5;
    /** ...and the turn rate below this, rad/s, so it is settled rather than swinging through. */
    public static double ON_TARGET_MAX_RATE = 0.6;

    // ---- target choice ---------------------------------------------------------------------
    public static boolean AUTO_RETARGET_ON_TIP = true;
    /** distanceToCellInLine: the other CELL must be this much closer to the shot line before it switches, DEGREES. */
    public static double LINE_PICK_HYST_DEG = 3.0;
    /**
     * HIVE distance (distanceToHive / distanceToCellInLine - the velocity tables) from the ODOMETRY
     * pose to the CELL's SURVEYED position (TurretConstants, plus the AIM_OFFSET_* trims), once the
     * pose is in field coordinates. The CELLS never move across the field (a tip only changes their
     * height), so this is steady whether or not the camera sees the tags; the camera still corrects
     * the robot pose (RELOCALIZE_ENABLED), which is how it keeps the distance right. false = to the
     * camera-tracked CELL estimate, which a partial / off-centre view of the tags can drag far away.
     */
    public static boolean DISTANCE_FROM_SURVEYED = true;
    /**
     * AIM (turret tracking and auto-align) at the same point the distance uses: the CELL's SURVEYED
     * position from the ODOMETRY pose, once the pose is in field coordinates. The camera then only
     * corrects the robot pose (RELOCALIZE_ENABLED); it never steers the aim directly, so a partial
     * tag view, a re-acquire or a swinging HIVE cannot pull the turret off. false = aim at the
     * camera-tracked CELL estimate (the old behaviour).
     */
    public static boolean AIM_FROM_SURVEYED = true;

    // ---- camera pose fixes: only from good frames ---------------------------------------------
    /** No CELL measurement at all from a frame taken while the robot moved faster than this, in/s (blur). */
    public static double VISION_MAX_SPEED_IN_S = 40.0;
    /**
     * No pose fix from a frame taken while the robot moved faster than this, in/s, or turned faster
     * than RELOCALIZE_MAX_TURN_DEG_S. Odometry carries the pose while driving; the camera corrects it
     * when the robot is (nearly) still, where its frames are sharp and their timing does not matter.
     */
    public static double RELOCALIZE_MAX_SPEED_IN_S = 60.0;
    public static double RELOCALIZE_MAX_TURN_DEG_S = 120.0;
    /**
     * CAMERA ON THE TURRET: no CELL measurement from a frame taken while the turret turned faster than
     * VISION_MAX_TURRET_RATE_DEG_S (blur), and no pose fix / aim-correction learning above
     * RELOCALIZE_MAX_TURRET_RATE_DEG_S (the turret angle at the frame is then less certain).
     */
    public static double VISION_MAX_TURRET_RATE_DEG_S = 180.0;
    public static double RELOCALIZE_MAX_TURRET_RATE_DEG_S = 45.0;
    /**
     * TURRET AIM CORRECTION (camera on the turret): each good frame compares the direction the camera
     * SEES our CELL in with the direction odometry + the turret encoder say it should be. The
     * difference - turret slip, a bad zero, mount offset, or the robot pose a little off sideways -
     * is learned slowly into turretCorrectionDeg(), which the turret teleop adds to every aim, so the
     * shot follows what the camera actually sees. Shown as "Aim correction" in telemetry.
     * TURRET_CORRECTION_TAU_S = how fast it learns (time to take most of a steady error, seconds);
     * one frame further off than TURRET_CORRECTION_MAX_STEP_DEG is ignored (bad frame); the total
     * is capped at TURRET_CORRECTION_MAX_DEG. Read live.
     */
    public static boolean TURRET_CORRECTION_ENABLED = true;
    public static double TURRET_CORRECTION_TAU_S = 1.0;
    public static double TURRET_CORRECTION_MAX_STEP_DEG = 8.0;
    public static double TURRET_CORRECTION_MAX_DEG = 15.0;
    /** Only learn from a CELL this far away or more / less, INCHES (close up a pose error looks like a big angle). */
    public static double TURRET_CORRECTION_MIN_RANGE_IN = 24.0;
    public static double TURRET_CORRECTION_MAX_RANGE_IN = 130.0;
    /**
     * HIVE motion (a tip): each tag's height is followed with a fast and a slow filter; when they
     * differ by more than HIVE_MOTION_IN the CELL is MOVING, and its frames neither update its
     * estimate nor fix the pose until HIVE_SETTLE_S after it is still again. A tip moves the tags
     * ~15 in up or down over 2.5-5 s, so it shows here well before the CELL reads as flipped.
     */
    public static double HIVE_MOTION_IN = 1.0;
    public static double HIVE_SETTLE_S = 0.3;
    public static double HEIGHT_FAST_ALPHA = 0.5;
    public static double HEIGHT_SLOW_ALPHA = 0.05;

    // ---- vision and estimate (as BiobuzzHiveAutoAlignTest) ------------------------------------
    public static double TAG_SIZE_IN = 3.25;
    public static int TIP_CONFIRM_FRAMES = 3;
    public static double UPRIGHT_ROLL_LIMIT_DEG = 90.0;
    public static boolean MANUAL_EXPOSURE = false;
    public static int DASHBOARD_FPS = 10;
    public static double RANGE_SIGMA_FRAC = 0.03;
    public static double RANGE_SIGMA_MIN_IN = 0.5; 
    public static double BEARING_SIGMA_DEG = 0.4;
    public static double LATERAL_SIGMA_MIN_IN = 0.25;
    public static double PARTIAL_CLUSTER_SIGMA_IN = 1.5;
    public static double PROCESS_NOISE_IN = 1.5; //0.3
    public static double PRIOR_SIGMA_IN = 5.0; //3.0
    public static double GATE_CHI2 = 13.8;
    public static int RESET_AFTER_REJECTS = 15;
    public static double MAX_MEASUREMENT_RANGE_IN = 144.0;
    public static double MAX_TURN_RATE_FOR_VISION_DEG_S = 150.0;
    public static int OFFSET_LEARN_SAMPLES = 60;
    public static int OFFSET_MIN_SAMPLES = 5;

    // ---- velocity drive --------------------------------------------------------------------
    public static double KS_RAMP_IN_S = 3.0;
    public static double WHEEL_SPEED_HEADROOM = 0.9;

    // =========================================================================================

    public enum CellState { UNKNOWN, UP, DOWN }

    /** One CELL: tag IDs, tip state, learned tag layout and the Kalman estimate of its aim point. */
    public static class Cell {
        public final String label;
        final int firstId;
        final double surveyX, surveyY, sideSign;

        CellState state = CellState.UNKNOWN, pending = CellState.UNKNOWN;
        int pendingFrames = 0;
        long lastSeenNanos = 0;

        boolean hasEstimate = false;
        double ex, ey, pxx, pxy, pyy;
        int rejects = 0;
        /** Consecutive full-cluster measurements accepted by the filter (re-localization). */
        int goodFrames = 0;
        /** This frame's measured aim point (odometry frame), INCHES. */
        double lastZx, lastZy;
        /** The last measurement was accepted by the filter as tracking (not acquired, not gated). */
        boolean accepted = false;
        /** The last measurement had every visible tag's offset from the cluster centre learned. */
        boolean allLearned = false;
        String lastResult = "never seen";

        final double[] offX = new double[4], offY = new double[4];
        final int[] offN = new int[4];

        int n, upright, inverted;
        final int[] ids = new int[4];
        final double[] fwd = new double[4], left = new double[4], up = new double[4];

        /** Per tag: fast / slow filtered height (inches above the camera frame's origin) and when it was last seen. */
        final double[] hFast = new double[4], hSlow = new double[4];
        final long[] hSeen = new long[4];
        /** The HIVE is moving (or only just stopped) at this CELL until this frame time. */
        long movingUntilNanos = 0;
        boolean moving = false;

        Cell(String label, int firstId, double surveyX, double surveyY) {
            this.label = label;
            this.firstId = firstId;
            this.surveyX = surveyX;
            this.surveyY = surveyY;
            this.sideSign = surveyX >= 0 ? 1.0 : -1.0;
        }

        boolean owns(int id) {
            return id >= firstId && id < firstId + 4;
        }

        double sigmaIn() {
            return Math.sqrt(Math.max(0.0, Math.max(pxx, pyy)));
        }
    }

    private final MecaTank mecaTank;
    /** The CELL distanceToCellInLine is measuring to. */
    private Cell lineCell = null;
    private boolean red;
    private Cell[] cells;
    private double allianceWallSign;
    private boolean fieldReferenced = false;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private boolean cameraControlsApplied = false;
    private long lastFrameNanos = 0;

    private static final int HISTORY = 128;
    private final long[] histT = new long[HISTORY];
    private final double[] histX = new double[HISTORY], histY = new double[HISTORY];
    private final double[] histH = new double[HISTORY], histW = new double[HISTORY], histV = new double[HISTORY];
    /** Turret angle and speed with each pose (camera on the turret), DEGREES and DEGREES/SECOND. */
    private final double[] histTur = new double[HISTORY], histTurW = new double[HISTORY];
    private int histHead = -1, histCount = 0;

    private boolean engaged = false;
    /** The caller is shooting (turret teleop): no camera pose fixes until it clears this. */
    private boolean holdPose = false;
    /** Turret tracking: the CELL and the slewed aim point (see turretAimPoint). */
    private Cell turretCell = null;
    private boolean turretAimSet = false;
    private double turretAimX, turretAimY;
    private Cell target = null;
    private boolean aimPointSet = false;
    private double aimX, aimY;
    private double turnCmd = 0.0, headingErrDeg = 0.0, distanceIn = 0.0;
    /**
     * Turn rate, rad/s CCW, differentiated from the odometry heading every update(). NOT the
     * localizer's reported angVel: its issue-#617 workaround can add a permanent 2*PI offset, and
     * folding that back out only works below PI rad/s - the aim turns faster than that, and a
     * wrong-signed rate made the look-ahead brake and push at the wrong moments (back-and-forth).
     */
    private double measuredYawRate = 0.0;
    private double lastHeading = Double.NaN;
    private long lastUpdateNanos = 0;
    /** This loop's period from our own timestamps, SECONDS (used instead of the caller's dt). */
    private double stepS = 0.02;
    /** Averaged loop time, SECONDS, and the gains it allowed on the last turnRate(). */
    private double loopS = 0.02, kpUsed = 0.0, decelUsed = 0.0;
    /** Low-pass on the differentiated turn rate, 0..1 per loop (1 = raw). */
    public static double YAW_RATE_FILTER = 0.6;
    /**
     * When the stick is also asking to translate, rotation may use at most this fraction of the
     * wheel speed, so a big aim turn cannot starve the driving (or the wheel lock's push-back).
     */
    public static double ROTATION_WHEEL_SHARE = 0.7;
    private boolean onTarget = false;
    private String lastEvent = "";
    private Launcher launcher = Launcher.POLLEN;
    /** The field pose is only a guess (default start pose): the first camera fix is always taken. */
    private boolean poseIsGuess = false;
    /** Learned turret aim correction, DEGREES, + = the barrel really points further LEFT than the encoder says. */
    private double turretCorrectionDeg = 0.0;
    private long lastCorrectionFrameNs = 0;
    private int correctionFrames = 0;
    /**
     * Tip detection on (default): each CELL's up / down state is followed, the aim switches CELL on a
     * confirmed tip, and frames from a moving (tipping) HIVE are not measured. Off: no up / down
     * state, no switch on a tip (the CELL is chosen by side / distance only) and no HIVE-motion
     * pause. An upside-down CELL's tags are still never measured (their layout is different).
     */
    private boolean tipDetection = true;
    /** Camera pose fixes taken this opmode. */
    private int fixCount = 0;
    /** A pose correction the caller has not applied yet, field INCHES, or null. */
    private double[] pendingCorrection = null;
    private String lastFix = "none";

    private static double cachedVoltage = 12.0;
    private static final ElapsedTime voltageTimer = new ElapsedTime();

    /**
     * Opens the camera with BOTH alliances' tags in the library (so the alliance can still change
     * in INIT without reopening it); only the selected alliance's IDs are ever used.
     */
    public HiveAligner(HardwareMap hardwareMap, MecaTank mecaTank, boolean red) {
        this(hardwareMap, mecaTank, red, true);
    }

    /** @param openCamera false = no camera at all: CELLS stay at their surveyed positions (odometry only). */
    public HiveAligner(HardwareMap hardwareMap, MecaTank mecaTank, boolean red, boolean openCamera) {
        this.mecaTank = mecaTank;
        setAlliance(red);
        if (!openCamera) return;
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) library.addTag(id, "HIVE tag " + id, TAG_SIZE_IN, DistanceUnit.INCH);
        try {
            aprilTag = new AprilTagProcessor.Builder()
                    .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                    .setTagLibrary(library.build())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setLensIntrinsics(TurretConstants.CAMERA_FX, TurretConstants.CAMERA_FY,
                            TurretConstants.CAMERA_CX, TurretConstants.CAMERA_CY)
                    .setDrawTagID(true)
                    .setDrawTagOutline(true)
                    .build();
            aprilTag.setDecimation(TurretConstants.APRILTAG_DECIMATION);
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, TurretConstants.WEBCAM_NAME))
                    .setCameraResolution(new Size(TurretConstants.STREAM_WIDTH, TurretConstants.STREAM_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag)
                    .build();
            FtcDashboard.getInstance().startCameraStream(visionPortal, DASHBOARD_FPS);
        } catch (Exception e) {
            visionPortal = null;
            aprilTag = null;
        }
    }

    /** Picks which alliance's two CELLS to track. Forgets anything learned about the other set. */
    /** Turns tip detection on / off (see tipDetection). Cheap: call every loop if you like. */
    public void setTipDetection(boolean on) {
        if (on == tipDetection) return;
        tipDetection = on;
        for (Cell c : cells) {
            c.state = CellState.UNKNOWN;
            c.pending = CellState.UNKNOWN;
            c.pendingFrames = 0;
            c.moving = false;
            c.movingUntilNanos = 0;
        }
    }

    public boolean tipDetection() {
        return tipDetection;
    }

    public void setAlliance(boolean red) {
        if (cells != null && red == this.red) return;
        this.red = red;
        allianceWallSign = red ? -1.0 : 1.0;
        cells = red
                ? new Cell[]{
                        new Cell("RED SCORING-SIDE CELL", 30, TurretConstants.RED_LEFT_X_IN, TurretConstants.RED_LEFT_Y_IN),
                        new Cell("RED AUDIENCE-SIDE CELL", 34, TurretConstants.RED_RIGHT_X_IN, TurretConstants.RED_RIGHT_Y_IN)}
                : new Cell[]{
                        new Cell("BLUE AUDIENCE-SIDE CELL", 38, TurretConstants.BLUE_RIGHT_X_IN, TurretConstants.BLUE_RIGHT_Y_IN),
                        new Cell("BLUE SCORING-SIDE CELL", 42, TurretConstants.BLUE_LEFT_X_IN, TurretConstants.BLUE_LEFT_Y_IN)};
        if (fieldReferenced) seedSurveyedPrior();
        turretCell = null;
        release();
    }

    /**
     * Call once the pose is in FIELD coordinates (e.g. restored from an auto): the CELLS start at
     * their surveyed positions, so the robot can aim before the camera has seen them.
     */
    public void setFieldReferenced() {
        setFieldReferenced(false);
    }

    /**
     * @param guess the pose is a default start pose rather than one the auto ended at, so the
     *              first camera fix is applied whatever its size (see RELOCALIZE_ENABLED)
     */
    public void setFieldReferenced(boolean guess) {
        fieldReferenced = true;
        poseIsGuess = guess;
        seedSurveyedPrior();
    }

    /** Which shooter's exit the aim lines up from now on. */
    public void setLauncher(Launcher l) {
        launcher = l;
    }

    public Launcher launcher() {
        return launcher;
    }

    private double launcherOffsetX() {
        return launcherOffsetX(launcher);
    }

    private static double launcherOffsetX(Launcher l) {
        switch (l) {
            case NECTAR:
                return NECTAR_LAUNCHER_OFFSET_X_IN;
            case BOTH:
                return 0.5 * (POLLEN_LAUNCHER_OFFSET_X_IN + NECTAR_LAUNCHER_OFFSET_X_IN);
            default:
                return POLLEN_LAUNCHER_OFFSET_X_IN;
        }
    }

    /**
     * A camera fix to apply to the robot pose, {dx, dy} field INCHES, once; null if there is none.
     * The aligner has already moved its own CELL estimates and pose history by it, so the caller
     * must add it to the drive pose straight away.
     */
    public double[] takePoseCorrection() {
        double[] c = pendingCorrection;
        pendingCorrection = null;
        return c;
    }

    /** Last re-localization, for telemetry. */
    public String lastFix() {
        return lastFix;
    }

    private void seedSurveyedPrior() {
        double p = PRIOR_SIGMA_IN * PRIOR_SIGMA_IN;
        for (Cell c : cells) {
            if (c.hasEstimate) continue;
            initEstimate(c, c.surveyX, c.surveyY, p, 0.0, p);
            c.lastResult = "surveyed prior";
        }
    }

    /** Every loop, with the pose updated this loop. */
    public void update(long nowNanos, Pose2d pose, PoseVelocity2d robotVel, double dt) {
        if (visionPortal != null && !cameraControlsApplied
                && visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
            applyCameraControls();
        }
        // Timed from our own timestamps, so the rate and loop time are right whatever dt the caller has.
        double heading = pose.heading.toDouble();
        double ownDt = lastUpdateNanos == 0 ? 0.0 : (nowNanos - lastUpdateNanos) / 1e9;
        lastUpdateNanos = nowNanos;
        if (!Double.isNaN(lastHeading) && ownDt > 1e-3 && ownDt < 0.25) {
            double raw = wrap(heading - lastHeading) / ownDt;
            measuredYawRate += YAW_RATE_FILTER * (raw - measuredYawRate);
            loopS += 0.1 * (Range.clip(ownDt, 0.005, 0.2) - loopS);
            stepS = Range.clip(ownDt, 0.001, 0.1);
        }
        lastHeading = heading;
        double speed = robotVel == null ? 0.0 : robotVel.linearVel.norm();
        pushPose(nowNanos, pose.position.x, pose.position.y, pose.heading.toDouble(), measuredYawRate, speed);
        double q = PROCESS_NOISE_IN * PROCESS_NOISE_IN * stepS;
        for (Cell c : cells) {
            if (c.hasEstimate) {
                c.pxx += q;
                c.pyy += q;
            }
        }
        processVision();
    }

    /** Start aiming: picks the target and starts the turn command from the measured yaw rate. */
    public void engage(Pose2d pose, PoseVelocity2d robotVel) {
        engaged = true;
        target = pickTarget(pose);
        aimPointSet = false;
        turnCmd = measuredYawRate;
        onTarget = false;
        if (target != null) lastEvent = "LOCKED ON " + target.label;
    }

    public void release() {
        engaged = false;
        target = null;
        aimPointSet = false;
        onTarget = false;
    }

    public boolean engaged() {
        return engaged;
    }

    public boolean hasTarget() {
        return engaged && target != null;
    }

    public boolean onTarget() {
        return hasTarget() && onTarget;
    }

    /**
     * Turn rate to aim the shot line through the target, rad/s CCW, for this loop.
     * @param cmdVx,cmdVy   the FIELD velocity being commanded this loop, in/s (turn feedforward)
     * @param allowRetarget false while a shot is feeding: the target is held
     * @return NaN while nothing has been seen to aim at
     */
    public double turnRate(Pose2d pose, double cmdVx, double cmdVy, double dt, boolean allowRetarget) {
        if (!engaged) return Double.NaN;
        dt = stepS;
        if (target == null) {
            target = pickTarget(pose);
            if (target == null) return Double.NaN;
            lastEvent = "LOCKED ON " + target.label;
            aimPointSet = false;
        }
        if (allowRetarget) {
            Cell side = sideTargeting() ? sideCell(pose) : null;
            if (side != null) {
                if (side != target) {
                    target = side;
                    aimPointSet = false;
                    lastEvent = "CROSSED OVER - NOW " + target.label;
                }
            } else {
                retargetIfTipped();
            }
        }

        if (!aimPointSet) {
            aimX = aimSrcX(target);
            aimY = aimSrcY(target);
            aimPointSet = true;
        } else {
            double ddx = aimSrcX(target) - aimX, ddy = aimSrcY(target) - aimY;
            double d = Math.hypot(ddx, ddy), step = AIM_POINT_SLEW_IN_S * dt;
            if (d > step) {
                ddx *= step / d;
                ddy *= step / d;
            }
            aimX += ddx;
            aimY += ddy;
        }

        double x = pose.position.x, y = pose.position.y, h = pose.heading.toDouble();
        double dx = aimX - x, dy = aimY - y;
        double r = Math.max(1e-6, Math.hypot(dx, dy));
        distanceIn = r;

        // A line leaving (lx, ly) at angle psi (robot frame) passes through a point at range r and
        // bearing phi iff r*sin(phi - psi) = ly*cos(psi) - lx*sin(psi).
        double psi = Math.toRadians(LAUNCHER_YAW_DEG);
        double lateral = LAUNCHER_OFFSET_Y_IN * Math.cos(psi) - launcherOffsetX() * Math.sin(psi);
        double phi = psi + (Math.abs(lateral) < r ? Math.asin(lateral / r) : 0.0);
        double err = wrap(Math.atan2(dy, dx) - phi - h);
        headingErrDeg = Math.toDegrees(err);

        double ff = TURN_FEEDFORWARD ? (dy * cmdVx - dx * cmdVy) / (r * r) : 0.0;
        // The error is closing at (measured rate - bearing rate); judge it where the robot will be
        // once the drive has caught up, so the aim brakes early instead of swinging past.
        double closing = measuredYawRate - ff;
        kpUsed = Math.min(HEADING_KP, LOOP_GAIN_LIMIT / loopS);
        decelUsed = Math.min(TURN_DECEL, LOOP_DECEL_LIMIT / loopS);
        double ePred = err - (TURN_LEAD_S + loopS) * closing;
        double m = Math.abs(ePred);
        // Fastest rate that can still stop within the remaining error at the braking rate, and a
        // plain proportional term for the last few degrees.
        double fbMag = Math.toDegrees(m) < HEADING_DEADBAND_DEG ? 0.0
                : Math.min(MAX_TURN_RATE, Math.min(Math.sqrt(2.0 * decelUsed * m), kpUsed * m));
        double want = Range.clip(ff + Math.copySign(fbMag, ePred), -MAX_TURN_RATE, MAX_TURN_RATE);
        if (want * turnCmd < 0) turnCmd = 0.0;
        if (Math.abs(want) > Math.abs(turnCmd)) {
            double step = MAX_TURN_ACCEL * dt;
            turnCmd += Range.clip(want - turnCmd, -step, step);
        } else {
            turnCmd = want;   // slowing down follows the braking curve at once
        }

        onTarget = Math.abs(headingErrDeg) < ON_TARGET_DEG && Math.abs(closing) < ON_TARGET_MAX_RATE;
        return turnCmd;
    }

    // ---- turret tracking -------------------------------------------------------------------

    /**
     * Turret robot: the field point the turret should aim at this loop, {x, y} INCHES, or null while
     * no CELL is known. Picks the CELL like the chassis aim does (our CELL on the robot's half with a
     * field pose, else the up / nearest one, switching on a confirmed tip) and slews the aim point at
     * AIM_POINT_SLEW_IN_S so a camera correction never steps the turret. Call every loop, after update().
     * @param allowRetarget false while a shot is feeding: the CELL is held
     */
    public double[] turretAimPoint(Pose2d pose, boolean allowRetarget) {
        if (turretCell == null || allowRetarget) {
            Cell want = sideTargeting() ? sideCell(pose) : null;
            if (want == null && turretCell != null) {
                want = turretCell;
                Cell other = turretCell == cells[0] ? cells[1] : cells[0];
                if (tipDetection && AUTO_RETARGET_ON_TIP && other.hasEstimate && effectiveState(turretCell, other) == CellState.DOWN) {
                    want = other;
                }
            }
            if (want == null) want = pickTarget(pose);
            if (want != turretCell) {
                turretCell = want;
                turretAimSet = false;
                if (want != null) lastEvent = "TURRET ON " + want.label;
            }
        }
        if (turretCell == null) return null;
        if (!turretAimSet) {
            turretAimX = aimSrcX(turretCell);
            turretAimY = aimSrcY(turretCell);
            turretAimSet = true;
        } else {
            double ddx = aimSrcX(turretCell) - turretAimX, ddy = aimSrcY(turretCell) - turretAimY;
            double d = Math.hypot(ddx, ddy), step = AIM_POINT_SLEW_IN_S * stepS;
            if (d > step) {
                ddx *= step / d;
                ddy *= step / d;
            }
            turretAimX += ddx;
            turretAimY += ddy;
        }
        return new double[]{turretAimX, turretAimY};
    }

    /**
     * The point the HIVE distance is measured to for the turret's CELL, {x, y} INCHES (surveyed with
     * DISTANCE_FROM_SURVEYED, else the camera estimate), or null before turretAimPoint picked one.
     */
    public double[] turretDistancePoint() {
        if (turretCell == null || !distKnown(turretCell)) return null;
        return new double[]{distX(turretCell), distY(turretCell)};
    }

    /**
     * The CELL the turret aims at - or would aim at if tracking were on - and the point the HIVE
     * distance is measured to, {x, y} INCHES; null if no CELL is known. With SIDE_TARGETING and a field
     * pose: our CELL on the robot's half, so the distance (velocity table) is right wherever the
     * robot or turret is pointing.
     */
    public double[] targetCellPoint(Pose2d pose) {
        Cell c = targetCellFor(pose);
        return c == null || !distKnown(c) ? null : new double[]{distX(c), distY(c)};
    }

    public String targetCellLabel(Pose2d pose) {
        Cell c = targetCellFor(pose);
        return c == null ? null : c.label;
    }

    private Cell targetCellFor(Pose2d pose) {
        if (sideTargeting()) {
            Cell side = sideCell(pose);
            if (side != null) return side;
        }
        return turretCell != null ? turretCell : pickTarget(pose);
    }

    /** Label of the CELL the turret is on, or null. */
    public String turretCellLabel() {
        return turretCell == null ? null : turretCell.label;
    }

    /** true while shooting: camera pose fixes wait until it is false again (they would move the aim mid-volley). */
    public void setHoldPose(boolean hold) {
        holdPose = hold;
    }

    /** Robot turn rate measured from the odometry heading, rad/s CCW (smoothed). */
    public double yawRate() {
        return measuredYawRate;
    }

    // ---- target choice ---------------------------------------------------------------------

    /**
     * With SIDE_TARGETING and a field pose: our CELL on the robot's half. Otherwise (or before that
     * CELL has an estimate): our CELL that is UP; if neither is known, the closest one not known
     * to be down.
     */
    private boolean sideTargeting() {
        return SIDE_TARGETING && fieldReferenced;
    }

    /** Our CELL on the robot's half of the field (same sign of x), if it has an estimate. */
    private Cell sideCell(Pose2d pose) {
        double s = pose.position.x >= 0 ? 1.0 : -1.0;
        for (Cell c : cells) if (c.hasEstimate && c.sideSign == s) return c;
        return null;
    }

    private Cell pickTarget(Pose2d pose) {
        if (sideTargeting()) {
            Cell side = sideCell(pose);
            if (side != null) return side;
        }
        Cell up = null, best = null, any = null;
        double bestD = Double.MAX_VALUE, anyD = Double.MAX_VALUE;
        for (int i = 0; i < 2; i++) {
            Cell c = cells[i];
            if (!c.hasEstimate) continue;
            CellState s = effectiveState(c, cells[1 - i]);
            double d = Math.hypot(c.ex - pose.position.x, c.ey - pose.position.y);
            if (s == CellState.UP) up = c;
            if (s != CellState.DOWN && d < bestD) {
                bestD = d;
                best = c;
            }
            if (d < anyD) {
                anyD = d;
                any = c;
            }
        }
        return up != null ? up : best != null ? best : any;
    }

    private void retargetIfTipped() {
        if (!tipDetection || !AUTO_RETARGET_ON_TIP || target == null) return;
        Cell other = target == cells[0] ? cells[1] : cells[0];
        if (other.hasEstimate && effectiveState(target, other) == CellState.DOWN) {
            target = other;
            aimPointSet = false;
            lastEvent = "CELL TIPPED - SWITCHED TO " + target.label;
        }
    }

    private static CellState effectiveState(Cell c, Cell other) {
        boolean ck = c.state != CellState.UNKNOWN, ok = other.state != CellState.UNKNOWN;
        if (ck && ok && c.state == other.state) {
            return c.lastSeenNanos >= other.lastSeenNanos ? c.state : opposite(other.state);
        }
        if (ck) return c.state;
        if (ok) return opposite(other.state);
        return CellState.UNKNOWN;
    }

    private static CellState opposite(CellState s) {
        return s == CellState.UP ? CellState.DOWN : s == CellState.DOWN ? CellState.UP : CellState.UNKNOWN;
    }

    // ---- vision -> estimate ------------------------------------------------------------------

    private void processVision() {
        if (aprilTag == null) return;
        // FRESH detections only: the same frame fed twice would make the filter over-confident.
        List<AprilTagDetection> dets = aprilTag.getFreshDetections();
        if (dets == null) return;
        for (Cell c : cells) {
            c.n = 0;
            c.upright = c.inverted = 0;
        }
        long frameNanos = 0;
        for (AprilTagDetection raw : dets) {
            if (!(raw instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection det = (AprilTagSingleDetection) raw;
            if (det.metadata == null || det.ftcPose == null) continue;
            Cell owner = null;
            for (Cell c : cells) if (c.owns(det.id)) owner = c;
            if (owner == null || owner.n >= 4) continue;   // not our alliance: dropped here
            double[] rb = Turret.cameraToMount(det.ftcPose.x, det.ftcPose.y, det.ftcPose.z);   // robot frame below
            owner.ids[owner.n] = det.id - owner.firstId;
            owner.fwd[owner.n] = rb[0];
            owner.left[owner.n] = rb[1];
            owner.up[owner.n] = rb[2];
            owner.n++;
            double roll = wrapDeg(det.ftcPose.roll - TurretConstants.CAMERA_MOUNT_ROLL_DEG);
            if (Math.abs(roll) < UPRIGHT_ROLL_LIMIT_DEG) owner.upright++;
            else owner.inverted++;
            frameNanos = det.frameAcquisitionNanoTime;
        }
        if (frameNanos == 0) return;
        lastFrameNanos = frameNanos;

        double[] cap = lookupPose(frameNanos);
        // Mount frame -> robot frame, with the turret angle AT THE FRAME (camera on the turret).
        double barrelDeg = cap == null ? 0.0 : cap[5] + TurretConstants.TURRET_MOUNT_OFFSET_DEG + turretCorrectionDeg();
        double turretRateDegS = cap == null ? 0.0 : Math.abs(cap[6]);
        for (Cell c : cells) {
            for (int k = 0; k < c.n; k++) {
                double[] r = Turret.mountToRobot(c.fwd[k], c.left[k], barrelDeg);
                c.fwd[k] = r[0];
                c.left[k] = r[1];
            }
        }
        boolean turretOnCam = TurretConstants.CAMERA_ON_TURRET;
        for (Cell c : cells) {
            if (c.n == 0) continue;
            c.lastSeenNanos = frameNanos;
            if (tipDetection) debounce(c, c.upright >= c.inverted ? CellState.UP : CellState.DOWN);
            if (c.inverted > c.upright) {
                c.lastResult = "upside down - not measured";
                continue;
            }
            if (cap == null) {
                c.lastResult = "frame older than pose history";
                continue;
            }
            if (Math.abs(Math.toDegrees(cap[3])) > MAX_TURN_RATE_FOR_VISION_DEG_S) {
                c.lastResult = "turning too fast (blur)";
                continue;
            }
            if (cap[4] > VISION_MAX_SPEED_IN_S) {
                c.lastResult = "driving too fast (blur)";
                continue;
            }
            if (turretOnCam && turretRateDegS > VISION_MAX_TURRET_RATE_DEG_S) {
                c.lastResult = "turret turning too fast (blur)";
                continue;
            }
            if (tipDetection && hiveMoving(c, frameNanos)) {
                c.goodFrames = 0;
                c.lastResult = "HIVE moving - not measured";
                continue;
            }
            measure(c, cap);
            c.goodFrames = c.accepted && (c.n == 4 || (c.n >= 2 && c.allLearned)) ? c.goodFrames + 1 : 0;
            boolean steady = cap[4] <= RELOCALIZE_MAX_SPEED_IN_S && Math.abs(Math.toDegrees(cap[3])) <= RELOCALIZE_MAX_TURN_DEG_S
                    && (!turretOnCam || turretRateDegS <= RELOCALIZE_MAX_TURRET_RATE_DEG_S);
            if (steady) learnTurretCorrection(c, cap, frameNanos);
            if (steady) relocalize(c);
        }
    }

    /**
     * Follows each visible tag's height; true while the CELL is moving or settled less than
     * HIVE_SETTLE_S ago (see HIVE_MOTION_IN). A tag unseen for a while starts over (not moving).
     */
    private boolean hiveMoving(Cell c, long frameNanos) {
        boolean movingNow = false;
        for (int k = 0; k < c.n; k++) {
            int id = c.ids[k];
            double h = c.up[k];
            if (c.hSeen[id] == 0 || (frameNanos - c.hSeen[id]) / 1e9 > HIVE_SETTLE_S) {
                c.hFast[id] = h;
                c.hSlow[id] = h;
            } else {
                c.hFast[id] += HEIGHT_FAST_ALPHA * (h - c.hFast[id]);
                c.hSlow[id] += HEIGHT_SLOW_ALPHA * (h - c.hSlow[id]);
            }
            c.hSeen[id] = frameNanos;
            if (Math.abs(c.hFast[id] - c.hSlow[id]) > HIVE_MOTION_IN) movingNow = true;
        }
        if (movingNow) c.movingUntilNanos = frameNanos + (long) (HIVE_SETTLE_S * 1e9);
        c.moving = frameNanos < c.movingUntilNanos;
        return c.moving;
    }

    /**
     * TURRET AIM CORRECTION: from the turret pivot, the direction to where the camera measured our CELL
     * versus the direction to its surveyed position from the odometry pose. The measurement was made
     * with the current correction in, so the difference is what is still missing: learn it slowly.
     */
    private void learnTurretCorrection(Cell c, double[] cap, long frameNanos) {
        if (!TURRET_CORRECTION_ENABLED || !TurretConstants.CAMERA_ON_TURRET || !fieldReferenced || !c.accepted) return;
        if (!(c.n == 4 || (c.n >= 2 && c.allLearned))) return;
        double ch = Math.cos(cap[2]), sh = Math.sin(cap[2]);
        double px = cap[0] + ch * TurretConstants.TURRET_PIVOT_X_IN - sh * TurretConstants.TURRET_PIVOT_Y_IN;
        double py = cap[1] + sh * TurretConstants.TURRET_PIVOT_X_IN + ch * TurretConstants.TURRET_PIVOT_Y_IN;
        double sx = c.surveyX + c.sideSign * AIM_OFFSET_OUTWARD_IN;
        double sy = c.surveyY + allianceWallSign * AIM_OFFSET_TOWARD_ALLIANCE_IN;
        double range = Math.hypot(sx - px, sy - py);
        if (range < TURRET_CORRECTION_MIN_RANGE_IN || range > TURRET_CORRECTION_MAX_RANGE_IN) return;
        double want = Math.atan2(sy - py, sx - px), seen = Math.atan2(c.lastZy - py, c.lastZx - px);
        // seen = true direction - (missing correction), so missing = want - seen
        double missing = Math.toDegrees(wrap(want - seen));
        if (Math.abs(missing) > TURRET_CORRECTION_MAX_STEP_DEG) return;
        double frameDt = lastCorrectionFrameNs == 0 ? 0.033 : Range.clip((frameNanos - lastCorrectionFrameNs) / 1e9, 0.0, 0.2);
        lastCorrectionFrameNs = frameNanos;
        double a = Range.clip(frameDt / Math.max(0.05, TURRET_CORRECTION_TAU_S), 0.0, 1.0);
        turretCorrectionDeg = Range.clip(turretCorrectionDeg + a * missing,
                -TURRET_CORRECTION_MAX_DEG, TURRET_CORRECTION_MAX_DEG);
        correctionFrames++;
    }

    /**
     * Learned turret aim correction, DEGREES (see TURRET_CORRECTION_ENABLED): the barrel really points
     * this much further LEFT than the encoder says, so command the turret (aim - this). 0 when off.
     */
    public double turretCorrectionDeg() {
        return TURRET_CORRECTION_ENABLED && TurretConstants.CAMERA_ON_TURRET ? turretCorrectionDeg : 0.0;
    }

    /** Forget the learned correction (after a turret re-zero). */
    public void resetTurretCorrection() {
        turretCorrectionDeg = 0.0;
        lastCorrectionFrameNs = 0;
        correctionFrames = 0;
    }

    /** Frames the correction has learned from (telemetry). */
    public int turretCorrectionFrames() {
        return correctionFrames;
    }

    /**
     * Camera fix of the robot's x/y (see RELOCALIZE_ENABLED). The CELL estimates live in the
     * odometry frame, so a CELL tracked away from where it really is means the odometry is off by
     * that much: move the pose, both CELL estimates and the pose history together, so the aim
     * does not see a jump.
     */
    private void relocalize(Cell c) {
        if (!RELOCALIZE_ENABLED || !fieldReferenced || engaged || holdPose || pendingCorrection != null) return;
        if (RELOCALIZE_ONCE && fixCount > 0) return;
        if (c.goodFrames < RELOCALIZE_MIN_FRAMES || c.sigmaIn() > RELOCALIZE_MAX_SIGMA_IN) return;
        double sx = c.surveyX + c.sideSign * AIM_OFFSET_OUTWARD_IN;
        double sy = c.surveyY + allianceWallSign * AIM_OFFSET_TOWARD_ALLIANCE_IN;
        double dx = sx - c.ex, dy = sy - c.ey, d = Math.hypot(dx, dy);
        if (!poseIsGuess && d <= RELOCALIZE_THRESHOLD_IN) return;
        for (Cell k : cells) {
            if (k.hasEstimate) {
                k.ex += dx;
                k.ey += dy;
            }
            k.goodFrames = 0;
        }
        for (int i = 0; i < histCount; i++) {
            int j = (histHead - i + HISTORY) % HISTORY;
            histX[j] += dx;
            histY[j] += dy;
        }
        pendingCorrection = new double[]{dx, dy};
        poseIsGuess = false;
        fixCount++;
        lastFix = String.format("moved %.1f in (%+.1f, %+.1f) from %s", d, dx, dy, c.label);
        lastEvent = "POSE CORRECTED " + lastFix;
    }

    private void measure(Cell c, double[] cap) {
        c.accepted = false;
        double cx = cap[0], cy = cap[1], ch = Math.cos(cap[2]), sh = Math.sin(cap[2]);
        double[] fx = new double[4], fy = new double[4];
        for (int k = 0; k < c.n; k++) {
            fx[k] = cx + ch * c.fwd[k] - sh * c.left[k];
            fy[k] = cy + sh * c.fwd[k] + ch * c.left[k];
        }
        if (c.n == 4) {
            double mx = (fx[0] + fx[1] + fx[2] + fx[3]) / 4.0;
            double my = (fy[0] + fy[1] + fy[2] + fy[3]) / 4.0;
            for (int k = 0; k < 4; k++) {
                int id = c.ids[k];
                if (c.offN[id] < OFFSET_LEARN_SAMPLES) c.offN[id]++;
                double a = 1.0 / c.offN[id];
                c.offX[id] += a * ((fx[k] - mx) - c.offX[id]);
                c.offY[id] += a * ((fy[k] - my) - c.offY[id]);
            }
        }
        boolean allLearned = true;
        double zx = 0, zy = 0;
        for (int k = 0; k < c.n; k++) {
            int id = c.ids[k];
            boolean learned = c.offN[id] >= OFFSET_MIN_SAMPLES;
            allLearned &= learned;
            zx += fx[k] - (learned ? c.offX[id] : 0.0);
            zy += fy[k] - (learned ? c.offY[id] : 0.0);
        }
        c.allLearned = allLearned;
        zx = zx / c.n + c.sideSign * AIM_OFFSET_OUTWARD_IN;
        zy = zy / c.n + allianceWallSign * AIM_OFFSET_TOWARD_ALLIANCE_IN;
        c.lastZx = zx;
        c.lastZy = zy;

        double r = Math.hypot(zx - cx, zy - cy);
        if (r > MAX_MEASUREMENT_RANGE_IN || r < 1.0) {
            c.lastResult = "out of range";
            return;
        }
        double ux = (zx - cx) / r, uy = (zy - cy) / r;
        double sr = Math.max(RANGE_SIGMA_MIN_IN, RANGE_SIGMA_FRAC * r);
        double st = Math.max(LATERAL_SIGMA_MIN_IN, r * Math.toRadians(BEARING_SIGMA_DEG));
        double extra = (c.n < 4 && !allLearned) ? PARTIAL_CLUSTER_SIGMA_IN : 0.0;
        double sr2 = sr * sr, st2 = st * st, e2 = extra * extra;
        kalmanUpdate(c, zx, zy,
                sr2 * ux * ux + st2 * uy * uy + e2,
                (sr2 - st2) * ux * uy,
                sr2 * uy * uy + st2 * ux * ux + e2);
    }

    private void kalmanUpdate(Cell c, double zx, double zy, double rxx, double rxy, double ryy) {
        if (!c.hasEstimate) {
            initEstimate(c, zx, zy, rxx, rxy, ryy);
            c.lastResult = "acquired";
            return;
        }
        c.accepted = false;
        double sxx = c.pxx + rxx, sxy = c.pxy + rxy, syy = c.pyy + ryy;
        double det = sxx * syy - sxy * sxy;
        if (det <= 1e-12) return;
        double ixx = syy / det, ixy = -sxy / det, iyy = sxx / det;
        double vx = zx - c.ex, vy = zy - c.ey;
        double nis = vx * (ixx * vx + ixy * vy) + vy * (ixy * vx + iyy * vy);
        if (nis > GATE_CHI2) {
            c.rejects++;
            c.lastResult = "gated out (" + c.rejects + ")";
            if (c.rejects >= RESET_AFTER_REJECTS) {
                initEstimate(c, zx, zy, rxx, rxy, ryy);
                c.lastResult = "re-acquired";
            }
            return;
        }
        c.rejects = 0;
        c.accepted = true;
        c.lastResult = "tracking";
        double kxx = c.pxx * ixx + c.pxy * ixy, kxy = c.pxx * ixy + c.pxy * iyy;
        double kyx = c.pxy * ixx + c.pyy * ixy, kyy = c.pxy * ixy + c.pyy * iyy;
        c.ex += kxx * vx + kxy * vy;
        c.ey += kyx * vx + kyy * vy;
        double nxx = (1 - kxx) * c.pxx - kxy * c.pxy;
        double nxy = 0.5 * (((1 - kxx) * c.pxy - kxy * c.pyy) + (-kyx * c.pxx + (1 - kyy) * c.pxy));
        double nyy = -kyx * c.pxy + (1 - kyy) * c.pyy;
        c.pxx = nxx;
        c.pxy = nxy;
        c.pyy = nyy;
    }

    private static void initEstimate(Cell c, double x, double y, double pxx, double pxy, double pyy) {
        c.hasEstimate = true;
        c.ex = x;
        c.ey = y;
        c.pxx = pxx;
        c.pxy = pxy;
        c.pyy = pyy;
        c.rejects = 0;
    }

    private static void debounce(Cell cell, CellState seen) {
        if (seen == cell.state) {
            cell.pending = seen;
            cell.pendingFrames = 0;
            return;
        }
        if (seen == cell.pending) {
            cell.pendingFrames++;
        } else {
            cell.pending = seen;
            cell.pendingFrames = 1;
        }
        if (cell.pendingFrames >= TIP_CONFIRM_FRAMES) {
            cell.state = seen;
            cell.pendingFrames = 0;
        }
    }

    // ---- pose history ------------------------------------------------------------------------

    private void pushPose(long t, double x, double y, double h, double w, double v) {
        histHead = (histHead + 1) % HISTORY;
        histTur[histHead] = Turret.publishedAngleDeg(t);
        histTurW[histHead] = Turret.publishedRateDegS(t);
        histT[histHead] = t;
        histX[histHead] = x;
        histY[histHead] = y;
        histH[histHead] = h;
        histW[histHead] = w;
        histV[histHead] = v;
        if (histCount < HISTORY) histCount++;
    }

    private double[] lookupPose(long t) {
        if (histCount == 0) return null;
        int newer = histHead;
        if (t >= histT[newer]) return new double[]{histX[newer], histY[newer], histH[newer], histW[newer], histV[newer],
                histTur[newer], histTurW[newer]};
        for (int i = 1; i < histCount; i++) {
            int older = (histHead - i + HISTORY) % HISTORY;
            if (histT[older] <= t) {
                double a = (double) (t - histT[older]) / Math.max(1, histT[newer] - histT[older]);
                return new double[]{
                        histX[older] + a * (histX[newer] - histX[older]),
                        histY[older] + a * (histY[newer] - histY[older]),
                        histH[older] + a * wrap(histH[newer] - histH[older]),
                        histW[older] + a * (histW[newer] - histW[older]),
                        histV[older] + a * (histV[newer] - histV[older]),
                        histTur[older] + a * (histTur[newer] - histTur[older]),
                        histTurW[older] + a * (histTurW[newer] - histTurW[older])};
            }
            newer = older;
        }
        return null;
    }

    // ---- driving in physical units -----------------------------------------------------------

    /**
     * Robot-frame velocity (x forward, y left, in/s; w CCW rad/s) to wheel powers through Road
     * Runner's kinematics and kS/kV feedforward. Rotation is served first, translation gets the rest.
     */
    public static void driveRobotVelocity(MecaTank mecaTank, double vx, double vy, double w) {
        MecanumKinematics kin = mecaTank.drive.kinematics;
        double[] rot = wheels(kin, 0, 0, w);
        double[] tr = wheels(kin, vx, vy, 0);
        if (voltageTimer.milliseconds() > 250 || cachedVoltage <= 6.0) {
            double v = mecaTank.drive.voltageSensor.getVoltage();
            if (v > 6.0) cachedVoltage = v;
            voltageTimer.reset();
        }
        double voltage = cachedVoltage;
        double kVin = PARAMS.kV / PARAMS.inPerTick;
        double vMax = Math.max(1.0, WHEEL_SPEED_HEADROOM * (voltage - PARAMS.kS) / kVin);
        double rMax = 0, tMax = 0;
        for (double v : rot) rMax = Math.max(rMax, Math.abs(v));
        for (double v : tr) tMax = Math.max(tMax, Math.abs(v));
        double rCap = tMax > 1e-6 ? ROTATION_WHEEL_SHARE * vMax : vMax;
        if (rMax > rCap) for (int i = 0; i < 4; i++) rot[i] *= rCap / rMax;
        double k = 1.0;
        for (int i = 0; i < 4; i++) {
            if (tr[i] > 1e-9) k = Math.min(k, (vMax - rot[i]) / tr[i]);
            else if (tr[i] < -1e-9) k = Math.min(k, (-vMax - rot[i]) / tr[i]);
        }
        k = Range.clip(k, 0.0, 1.0);
        double[] p = new double[4];
        for (int i = 0; i < 4; i++) {
            double v = rot[i] + k * tr[i];
            double ks = Math.signum(v) * PARAMS.kS * Math.min(1.0, Math.abs(v) / Math.max(1e-9, KS_RAMP_IN_S));
            p[i] = (ks + kVin * v) / voltage;
        }
        // p is by WHEEL {lf, lb, rf, rb}; setWheelPowersGuarded takes motor PORTS {fl, bl, fr, br}.
        if (MecanumDrive.DRIVE_SIDES_SWAPPED) {
            mecaTank.setWheelPowersGuarded(-p[2], -p[3], -p[0], -p[1]);
        } else {
            mecaTank.setWheelPowersGuarded(p[0], p[1], p[2], p[3]);
        }
    }

    private static double[] wheels(MecanumKinematics kin, double vx, double vy, double w) {
        MecanumKinematics.WheelVelocities<Time> wv = kin.inverse(
                PoseVelocity2dDual.<Time>constant(new PoseVelocity2d(new Vector2d(vx, vy), w), 1));
        return new double[]{wv.leftFront.value(), wv.leftBack.value(),
                wv.rightFront.value(), wv.rightBack.value()};
    }

    // ---- camera ------------------------------------------------------------------------------

    private void applyCameraControls() {
        try {
            ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
            if (MANUAL_EXPOSURE) {
                if (exposure != null && exposure.isModeSupported(ExposureControl.Mode.Manual)) {
                    exposure.setMode(ExposureControl.Mode.Manual);
                    long lo = exposure.getMinExposure(TimeUnit.MILLISECONDS);
                    long hi = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
                    exposure.setExposure(Math.max(lo, Math.min(hi, TurretConstants.EXPOSURE_MS)), TimeUnit.MILLISECONDS);
                }
                GainControl gain = visionPortal.getCameraControl(GainControl.class);
                if (gain != null) {
                    int want = TurretConstants.GAIN < 0 ? gain.getMaxGain() : TurretConstants.GAIN;
                    gain.setGain(Math.max(gain.getMinGain(), Math.min(gain.getMaxGain(), want)));
                }
            } else if (exposure != null) {
                // Set auto EXPLICITLY - a UVC webcam keeps the last manual exposure until unplugged.
                for (ExposureControl.Mode mode : new ExposureControl.Mode[]{ExposureControl.Mode.AperturePriority,
                        ExposureControl.Mode.Auto, ExposureControl.Mode.ContinuousAuto}) {
                    if (exposure.isModeSupported(mode) && exposure.setMode(mode)) break;
                }
            }
        } catch (Exception ignored) {
        }
        cameraControlsApplied = true;
    }

    public String cameraState() {
        return visionPortal == null ? "NOT OPEN - check TurretConstants.WEBCAM_NAME" : String.valueOf(visionPortal.getCameraState());
    }

    /** Waits for a mid-open camera to settle before closing it. */
    public void close() {
        FtcDashboard.getInstance().stopCameraStream();
        if (visionPortal == null) return;
        long deadline = System.currentTimeMillis() + 1500;
        while (System.currentTimeMillis() < deadline) {
            VisionPortal.CameraState state = visionPortal.getCameraState();
            if (state == VisionPortal.CameraState.STREAMING || state == VisionPortal.CameraState.ERROR
                    || state == VisionPortal.CameraState.CAMERA_DEVICE_CLOSED) break;
            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                break;
            }
        }
        try {
            visionPortal.close();
        } catch (Exception ignored) {
        }
        visionPortal = null;
    }

    // ---- telemetry ---------------------------------------------------------------------------

    /** distanceToHive(pose, l) for the shooter currently set with setLauncher. */
    public double distanceToHive(Pose2d pose) {
        return distanceToHive(pose, launcher);
    }

    /**
     * Distance from shooter l's EXIT to the CELL it aims at (the locked target, otherwise the one
     * it would pick), INCHES - the distance the ball actually flies, so velocity tables measured
     * with it do not depend on where the shooter sits on the robot. NaN until the CELL has been
     * seen (or seeded from the surveyed positions). Measured on odometry, so it updates every loop.
     */
    public double distanceToHive(Pose2d pose, Launcher l) {
        Cell c = hasTarget() ? target : pickTarget(pose);
        if (c == null) return Double.NaN;
        double h = pose.heading.toDouble(), lx = launcherOffsetX(l), ly = LAUNCHER_OFFSET_Y_IN;
        double exitX = pose.position.x + Math.cos(h) * lx - Math.sin(h) * ly;
        double exitY = pose.position.y + Math.sin(h) * lx + Math.cos(h) * ly;
        return Math.hypot(distX(c) - exitX, distY(c) - exitY);
    }

    /**
     * For a shooter that is NOT being aimed (no auto-align, no turret tracking): the CELL the shot
     * line currently points at is the one being shot, so measure to it instead of to the CELL on
     * the robot's half. Picks, of our CELLS with an estimate, the one with the smallest angle between
     * the shot line (robot heading + LAUNCHER_YAW_DEG, from the POLLEN exit) and the bearing to it;
     * switches only when the other one is better by LINE_PICK_HYST_DEG, so it cannot flicker when the
     * robot points between them. Returns the distance from the exit, INCHES, or NaN if no CELL is known.
     */
    public double distanceToCellInLine(Pose2d pose) {
        double h = pose.heading.toDouble(), lx = launcherOffsetX(Launcher.POLLEN), ly = LAUNCHER_OFFSET_Y_IN;
        double exitX = pose.position.x + Math.cos(h) * lx - Math.sin(h) * ly;
        double exitY = pose.position.y + Math.sin(h) * lx + Math.cos(h) * ly;
        double shot = h + Math.toRadians(LAUNCHER_YAW_DEG);
        Cell best = null;
        double bestErr = Double.MAX_VALUE, currentErr = Double.MAX_VALUE;
        for (Cell c : cells) {
            if (!distKnown(c)) continue;
            double err = Math.abs(wrap(Math.atan2(distY(c) - exitY, distX(c) - exitX) - shot));
            if (err < bestErr) {
                bestErr = err;
                best = c;
            }
            if (c == lineCell) currentErr = err;
        }
        if (best == null) {
            lineCell = null;
            return Double.NaN;
        }
        if (lineCell == null || !distKnown(lineCell)
                || (best != lineCell && bestErr < currentErr - Math.toRadians(LINE_PICK_HYST_DEG))) {
            lineCell = best;
        }
        return Math.hypot(distX(lineCell) - exitX, distY(lineCell) - exitY);
    }

    /** Distances use the surveyed CELL position (DISTANCE_FROM_SURVEYED with a field pose). */
    private boolean distanceFromSurvey() {
        return DISTANCE_FROM_SURVEYED && fieldReferenced;
    }

    /** Where a distance is measured to for CELL c: surveyed (+ aim trims) or the camera estimate. */
    private double distX(Cell c) {
        return distanceFromSurvey() ? c.surveyX + c.sideSign * AIM_OFFSET_OUTWARD_IN : c.ex;
    }

    private double distY(Cell c) {
        return distanceFromSurvey() ? c.surveyY + allianceWallSign * AIM_OFFSET_TOWARD_ALLIANCE_IN : c.ey;
    }

    /** Where the AIM goes for CELL c: the surveyed point (AIM_FROM_SURVEYED with a field pose) or the camera estimate. */
    private double aimSrcX(Cell c) {
        return AIM_FROM_SURVEYED && fieldReferenced ? c.surveyX + c.sideSign * AIM_OFFSET_OUTWARD_IN : c.ex;
    }

    private double aimSrcY(Cell c) {
        return AIM_FROM_SURVEYED && fieldReferenced ? c.surveyY + allianceWallSign * AIM_OFFSET_TOWARD_ALLIANCE_IN : c.ey;
    }

    private boolean distKnown(Cell c) {
        return distanceFromSurvey() || c.hasEstimate;
    }

    /** Label of the CELL {@link #distanceToCellInLine} last measured to, or null. */
    public String lineCellLabel() {
        return lineCell == null ? null : lineCell.label;
    }

    /** Label of the CELL {@link #distanceToHive} measures to, or null. */
    public String distanceCellLabel(Pose2d pose) {
        Cell c = hasTarget() ? target : pickTarget(pose);
        return c == null ? null : c.label;
    }

    public void telemetry(Telemetry t) {
        if (hasTarget()) {
            t.addData("AIM", "%s  %s  err %.2f deg  %.0f in", onTarget ? "ON TARGET" : "aligning",
                    target.label, headingErrDeg, distanceIn);
        } else if (engaged) {
            t.addData("AIM", "SEARCHING - no %s CELL seen yet", red ? "RED" : "BLUE");
        }
        if (!lastEvent.isEmpty()) t.addData("   last", lastEvent);
        t.addData("   aiming", "%s shooter, %s, at the %s", launcher, sideTargeting() ? "CELL on the robot's half"
                : fieldReferenced ? "up / nearest CELL" : "up / nearest CELL (no field pose)",
                AIM_FROM_SURVEYED && fieldReferenced ? "surveyed CELL from odometry" : "camera CELL estimate");
        t.addData("   pose fix", RELOCALIZE_ENABLED ? (poseIsGuess ? "waiting for the first CELL sighting (start pose is a guess) - last: "
                : "last: ") + lastFix : "off");
        t.addData("   aim loop", "%.0f ms  (gain %.1f, braking %.1f%s)", loopS * 1000.0, kpUsed, decelUsed,
                kpUsed < HEADING_KP - 1e-6 ? " - LOWERED: loop is slow" : "");
        t.addData("   camera", "%s, last frame %s", cameraState(), lastFrameNanos == 0 ? "none"
                : String.format("%.0f ms ago", (System.nanoTime() - lastFrameNanos) / 1e6));
        for (int i = 0; i < 2; i++) {
            Cell c = cells[i];
            t.addData("   " + c.label, "%s%s  %s  %s", effectiveState(c, cells[1 - i]), c.moving ? " MOVING" : "",
                    c.hasEstimate ? String.format("(%.1f, %.1f) +/-%.1f", c.ex, c.ey, c.sigmaIn()) : "no estimate",
                    c.lastResult);
        }
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double wrapDeg(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}
