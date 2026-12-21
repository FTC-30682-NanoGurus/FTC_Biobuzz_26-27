package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import static org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive.PARAMS;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.DECODERobotConstants;
import org.firstinspires.ftc.teamcode.DECODE_subsystems.DecodeCAM;
import org.firstinspires.ftc.teamcode.DECODE_subsystems.Distance;
import org.firstinspires.ftc.teamcode.DECODE_subsystems.TrafficLight;
import org.firstinspires.ftc.teamcode.library.Control;
import org.firstinspires.ftc.teamcode.library.NGMotor;
import org.firstinspires.ftc.teamcode.library.Subsystem;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
//import org.firstinspires.ftc.teamcode.Pose2d;

@Config
public class MecaTank extends Subsystem {
    private NGMotor frontLeft, frontRight, backLeft, backRight;

    public TrafficLight trafficLight;
    private LazyImu imu; // IMU for field-centric control

    public Distance distance;
    public Distance rear_distance;
    private Telemetry telemetry;
    private double MAX_DRIVE_SPEED = 1;

    private boolean left_strafe = false;
    private boolean right_strafe = false;
    private boolean force_exit = false;

    private boolean fast_drive_direction = false;

    private boolean use_dead_wheel = false;
    private double distance_to_target = 0;
    private double starting_motion_profile_time = 0;

    private double fast_drive_speed = 0;
    private double starting_pos = 0;
    private double time_stop = 0;
    double currentFilterEstimate = 0;
    double previousFilterEstimate = 0;
    public static double kP = 0.02;  // Proportional constant
    public static double kI = 0.001;  // Integral constant
    public static double kD = 0.0005;

    public static double kP_heading = 0.04;
    public static double kD_heading = 0.002;
    public static boolean  motion_profile = true;
    public static double MAX_VEL = 5;
    public static double MAX_ACCEL = 0.8;
    public static double MAX_DECEL = -0.2;
    public static double kF = -0.05;// Feedforward constant
    double previousError = 0;
    double integral = 0;
    private boolean fast_drive = false;
    private double target = 0;

    private boolean update_distance = true;

    private boolean front_distance = true;
    public static double a = 0.6;
    private boolean auto_move = false;
    private double previousHeadingError = 0;
    double error;

    double targetHeading = 0;
    //public final Encoder par, perp;
    //private org.firstinspires.ftc.teamcode.Pose2d currentPose = new org.firstinspires.ftc.teamcode.Pose2d(0, 0, 0);
    private Pose2d currentPose = new Pose2d(0,0, 0);
    private static final double HEADING_KP = 0.012;
    private static final double HEADING_KS = 0.8701732592256377;
    private static final double DRIVE_KP = 0.008;   //Power per inch of error
    private static final double STRAFE_KP = 0.11;
    private static final double MAX_TURN_POWER = 0.85;
    private int prevParallelTicks = 0; //Tracks Forward/Backward
    private int prevPerpTicks = 0;     //Tracks Strafing
    private double prevImuHeadingRad = 0.0; //Tracks Heading
    private static final double TICKS_PER_INCH = 355.15835;
    private static final double TRACK_WIDTH_INCHES = 10.81983;
    private static final double DISTANCE_TOLERANCE = 1.0;
    private static final double HEADING_TOLERANCE = 2.0;
    private double lockTargetLF, lockTargetLR, lockTargetRF, lockTargetRR;
    private boolean wasLocked = false;
    private double kP_DRIVE_LOCK = 0.005;
    private ElapsedTime timer;
    public MecanumDrive drive;
    public DecodeCAM camera;

    public MecaTank(HardwareMap hardwareMap, Telemetry telemetry, Pose2d startPose){
        this.hardwareMapRef = hardwareMap;   // for the lazily-resolved drive voltage sensor
        frontLeft = new NGMotor(hardwareMap, telemetry, DECODERobotConstants.fl);
        frontRight = new NGMotor(hardwareMap, telemetry, DECODERobotConstants.fr);
        backLeft = new NGMotor(hardwareMap, telemetry, DECODERobotConstants.bl);
        backRight = new NGMotor(hardwareMap, telemetry, DECODERobotConstants.br);

        //distance = new Distance(hardwareMap, telemetry, RobotConstants.distance);
//        rear_distance = new Distance(hardwareMap, telemetry, RobotConstants.rear_distance);
        imu = new LazyImu(hardwareMap, "imu", new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        //trafficLight = new TrafficLight("Traffic Light", hardwareMap, telemetry, RobotConstants.red_led, RobotConstants.green_led);
        // Right side REVERSE, left side FORWARD. Must match MecanumDrive, which runs after this and
        // overwrites it - see the note there.
        backRight.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontLeft.setDirection(DcMotor.Direction.FORWARD);

        backRight.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);

        timer = new ElapsedTime();
        this.telemetry = telemetry;

        drive = new MecanumDrive(hardwareMap, startPose);
        imu.get().resetYaw();
    }
    public void overrideDriveIfShooting(boolean isShooting) {
        drive.updateLock(isShooting);
    }

    /**
     * When true (default, and what every existing opmode expects) updateAutoAlign() and
     * holdPosition() each run their own updatePoseEstimate().
     *
     * Each updatePoseEstimate() costs two IMU reads (getRobotYawPitchRollAngles +
     * getRobotAngularVelocity in TwoDeadWheelLocalizer), and those are I2C transactions that the
     * bulk read does not cover. An opmode that already calls updatePoseEstimate() once per loop can
     * set this false and avoid paying for the same reads two or three more times.
     *
     * Pose integration is delta-based, so sampling once instead of three times per loop integrates
     * the same total motion - it does not change the estimate.
     */
    private boolean autoPoseUpdate = true;

    public void setAutoPoseUpdate(boolean on) {
        this.autoPoseUpdate = on;
    }

    public void updateAutoAlign() {
        if (autoPoseUpdate) updatePoseEstimate();
        //telemetry.addData("Deadwheel Pose: ", "%.2f, %.2f", drive.pose.position.x, drive.pose.position.y);
        /*int currentParallelTicks = backLeft.getCurrentPosition();
        int currentPerpTicks = backRight.getCurrentPosition();
        double currentImuHeadingRad = imu.get().getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        int deltaParallelTicks = currentParallelTicks - prevParallelTicks;
        int deltaPerpTicks = currentPerpTicks - prevPerpTicks;
        double dHeading = AngleUnit.normalizeRadians(currentImuHeadingRad - prevImuHeadingRad);

        prevParallelTicks = currentParallelTicks;
        prevPerpTicks = currentPerpTicks;
        prevImuHeadingRad = currentImuHeadingRad;

        double dY_local = (double)deltaParallelTicks / TICKS_PER_INCH; // Forward/Backward travel
        double dX_local = (double)deltaPerpTicks / TICKS_PER_INCH;     // Strafing travel
        double currentHeading = currentPose.getHeading();
        double theta = currentHeading + (dHeading / 2.0);

        double dX_field = dX_local * Math.cos(theta) - dY_local * Math.sin(theta);
        double dY_field = dX_local * Math.sin(theta) + dY_local * Math.cos(theta);

        this.currentPose = new Pose2d(
                currentPose.getX() + dX_field,
                currentPose.getY() + dY_field,
                currentPose.getHeading() + dHeading // IMU-driven heading update
        );*/
    }

    public boolean holdPosition(Pose2d targetPose) {
        if (autoPoseUpdate) updatePoseEstimate();
        Pose2d currentPose = getPoseEstimate();

        // 1. Calculate Errors
        double errorX = targetPose.position.x - currentPose.position.x;
        double errorY = targetPose.position.y - currentPose.position.y;
        double errorH = targetPose.heading.toDouble() - currentPose.heading.toDouble();

        // Fix Angle Wrap (-180 to 180)
        while (errorH > Math.PI) errorH -= 2 * Math.PI;
        while (errorH <= -Math.PI) errorH += 2 * Math.PI;

        // 2. The Deadzone (Ignore Flywheel Vibration)
        // If error is tiny, pretend it is zero so motors don't jitter
        if (Math.abs(errorX) < 1.0) errorX = 0;
        if (Math.abs(errorY) < 1.0) errorY = 0;
        if (Math.abs(errorH) < Math.toRadians(2.0)) errorH = 0;

        //Calculate Power (PID)
        // Tune these if the robot shakes (too high) or drifts (too low)
        double xPower = errorX * 0.12;
        double yPower = errorY * 0.12;
        double hPower = errorH * 1.5;

        // 4. Field Centric Rotation
        double botHeading = currentPose.heading.toDouble();
        double rotX = xPower * Math.cos(-botHeading) - yPower * Math.sin(-botHeading);
        double rotY = xPower * Math.sin(-botHeading) + yPower * Math.cos(-botHeading);

        // 5. Apply Power
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(rotX, rotY), hPower));

        double velocity = getRobotVelocity(); // Ensure you have this helper method
        boolean isPositionCorrect = (errorX == 0 && errorY == 0 && errorH == 0);

        return (velocity < 2.0 && isPositionCorrect);
    }

    public void releaseLock() {

        // xIntegralSum = 0;
        // yIntegralSum = 0;
        // hIntegralSum = 0;
    }

    /**
     * Helper to get speed (hypotenuse of x and y velocity)
     */

    public void setPoseEstimate(Pose2d newPose) {
        drive.pose = newPose;
        /* this.currentPose = newPose;

        imu.get().resetYaw();
        prevImuHeadingRad = 0.0;*/
    }
    public Pose2d getPoseEstimate() {
        return drive.pose;
    }
    private PoseVelocity2d currentVelocity = new PoseVelocity2d(new Vector2d(0, 0), 0);

    /**
     * The real velocity reported by the localizer on the last updatePoseEstimate().
     * updatePoseEstimate() already computes this, so capturing it is free.
     *
     * NOTE: this is deliberately kept separate from getRobotVelocity() below. See that method.
     */
    private PoseVelocity2d measuredVelocity = new PoseVelocity2d(new Vector2d(0, 0), 0);

    public void updatePoseEstimate() {
        measuredVelocity = drive.updatePoseEstimate();
    }

    /**
     * WARNING - this returns 0.0 unconditionally.
     *
     * 'currentVelocity' is initialised to zero and never assigned anywhere in this class, so every
     * caller of getRobotVelocity() is reading a hard zero today. That silently disables the
     * "too fast to lock" guard in the DECODE teleops, makes the velocity gate in holdPosition()
     * always pass, and pins TargetingComputer's velocityTrust at 1.0.
     *
     * Left as-is on purpose so robot behaviour is unchanged. To adopt the real number, swap the
     * field below to measuredVelocity (or call getMeasuredVelocity()) and RE-TUNE the affected
     * thresholds - those guards will start firing for the first time.
     */
    public double getRobotVelocity() {
        if (currentVelocity == null || currentVelocity.linearVel == null) return 0.0;

        return currentVelocity.linearVel.norm();
    }

    /** The actual measured speed, in/s. Not yet wired into any control decision - see above. */
    public double getMeasuredVelocity() {
        if (measuredVelocity == null || measuredVelocity.linearVel == null) return 0.0;

        return measuredVelocity.linearVel.norm();
    }

    /**
     * Measured chassis angular velocity, rad/s, from the last updatePoseEstimate().
     *
     * Used by heading hold both to damp (a real derivative measurement, not a differenced error)
     * and to decide when the chassis has finished coasting out of a turn. Reads 0 unless
     * updatePoseEstimate() is being called each loop - smoothDriveNeedsPose() covers that.
     */
    public double getMeasuredAngVel() {
        if (measuredVelocity == null) return 0.0;
        return measuredVelocity.angVel;
    }

    public void driveFieldCentric(double strafe, double forward, double turn, double currentHeading) {
        double heading = drive.pose.heading.toDouble();

        double rotX = strafe * Math.cos(-heading) - forward * Math.sin(-heading);
        double rotY = strafe * Math.sin(-heading) + forward * Math.cos(-heading);

        drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(rotY, rotX),
                turn
        ));
        /*double inputPower = Math.hypot(strafe, forward);
        double inputAngle = Math.atan2(forward, strafe);

        double headingRad = Math.toRadians(currentHeading);
        double relativeAngle = inputAngle - headingRad;

        double rotatedStrafe = inputPower * Math.cos(relativeAngle);
        double rotatedForward = inputPower * Math.sin(relativeAngle);

        double lfPower = rotatedForward + rotatedStrafe + turn;
        double rfPower = rotatedForward - rotatedStrafe - turn;
        double lbPower = rotatedForward - rotatedStrafe + turn;
        double rbPower = rotatedForward + rotatedStrafe - turn;

        double maxPower = Math.max(Math.abs(lfPower), Math.abs(rfPower));
        maxPower = Math.max(maxPower, Math.max(Math.abs(lbPower), Math.abs(rbPower)));

        if (maxPower > 1.0) {
            lfPower /= maxPower; rfPower /= maxPower;
            lbPower /= maxPower; rbPower /= maxPower;
        }

        frontLeft.setPower(lfPower); frontRight.setPower(rfPower);
        backLeft.setPower(lbPower); backRight.setPower(rbPower);

        double headingInRadians = Math.toRadians(currentHeading);
        double rotatedStrafe = strafe * Math.cos(headingInRadians) - forward * Math.sin(headingInRadians);
        double rotatedForward = strafe * Math.sin(headingInRadians) + forward * Math.cos(headingInRadians);

        double lfPower = rotatedForward + rotatedStrafe + turn;
        double rfPower = rotatedForward - rotatedStrafe - turn;
        double lbPower = rotatedForward - rotatedStrafe + turn;
        double rbPower = rotatedForward + rotatedStrafe - turn;

        double maxPower = Math.abs(lfPower);
        maxPower = Math.max(maxPower, Math.abs(rfPower));
        maxPower = Math.max(maxPower, Math.abs(lbPower));
        maxPower = Math.max(maxPower, Math.abs(rbPower));

        if (maxPower > 1.0) {
            lfPower /= maxPower;
            rfPower /= maxPower;
            lbPower /= maxPower;
            rbPower /= maxPower;
        }

        frontLeft.setPower(lfPower);
        frontRight.setPower(rfPower);
        backLeft.setPower(lbPower);
        backRight.setPower(rbPower);
        */
    }
    public double calculateAutoTurnPower(double targetHeading, double currentHeading) {
        double error = targetHeading - currentHeading;
        while (error > 180)  error -= 360;
        while (error <= -180) error += 360;

        double turnPower = error * 0.015; //Multiply error by kP
        return Math.max(-MAX_TURN_POWER, Math.min(turnPower, MAX_TURN_POWER));

        /*double headingError = AngleUnit.DEGREES.normalize(targetHeading - currentHeading);
        double turnPower = headingError * HEADING_KP;
        return Math.max(-MAX_TURN_POWER, Math.min(turnPower, MAX_TURN_POWER));*/
    }

    public void driveRobotCentric(double strafe, double forward, double turn) {
        drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(forward, strafe),
                turn
        ));
        /*double lfPower = forward + strafe + turn;
        double rfPower = forward - strafe - turn;
        double lbPower = forward - strafe + turn;
        double rbPower = forward + strafe - turn;

        // Normalize speeds
        double maxPower = Math.max(Math.abs(lfPower), Math.abs(rfPower));
        maxPower = Math.max(maxPower, Math.max(Math.abs(lbPower), Math.abs(rbPower)));

        if (maxPower > 1.0) {
            lfPower /= maxPower; rfPower /= maxPower;
            lbPower /= maxPower; rbPower /= maxPower;
        }

        frontLeft.setPower(lfPower); frontRight.setPower(rfPower);
        backLeft.setPower(lbPower); backRight.setPower(rbPower);*/
    }

    public void moveToAngleBlocking(LinearOpMode opMode, Pose2d pose, double targetHeadingDeg, double angVel, double timeoutSec, boolean manualOverride) {
        double targetHeadingRad = Math.toRadians(targetHeadingDeg);

        Action moveAction = drive.actionBuilder(pose)
                .turnTo(targetHeadingRad, new TurnConstraints(angVel, 60, 80))
                .build();

        ElapsedTime moveTimer = new ElapsedTime();

        boolean active = true;

        com.acmerobotics.dashboard.telemetry.TelemetryPacket packet = new com.acmerobotics.dashboard.telemetry.TelemetryPacket();

        while (active && opMode.opModeIsActive() && moveTimer.seconds() < timeoutSec && !manualOverride) {
            active = moveAction.run(packet);
        }

        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }
    public void moveToPositionBlocking(LinearOpMode opMode, Pose2d pose, double targetX, double targetY, double targetHeadingDeg, double transVel, double timeoutSec, boolean manualOverride) {
        double targetHeadingRad = Math.toRadians(targetHeadingDeg);

        Action moveAction = drive.actionBuilder(pose)
                .strafeToLinearHeading(new Vector2d(targetX, targetY), targetHeadingRad, new TranslationalVelConstraint(transVel))
                .build();

        ElapsedTime moveTimer = new ElapsedTime();

        boolean active = true;

        com.acmerobotics.dashboard.telemetry.TelemetryPacket packet = new com.acmerobotics.dashboard.telemetry.TelemetryPacket();

        while (active && opMode.opModeIsActive() && moveTimer.seconds() < timeoutSec && !manualOverride) {
            active = moveAction.run(packet);
        }

        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        /*ElapsedTime timer = new ElapsedTime();

        while (opMode.opModeIsActive() && timer.seconds() < timeoutSec && !manualOverride) {
            updateAutoAlign();
            Pose2d pose = getPoseEstimate();

            //Field-Centric Error
            double xError = targetX - pose.getX();
            double yError = targetY - pose.getY();
            double headingError = targetHeadingDeg - Math.toDegrees(pose.getHeading());

            // Normalized Heading Error (-180 - 180)
            while (headingError > 180)  headingError -= 360;
            while (headingError <= -180) headingError += 360;

            double distanceError = Math.hypot(xError, yError);
            if (distanceError < DISTANCE_TOLERANCE && Math.abs(headingError) < HEADING_TOLERANCE) {
                break;
            }

            //Rotated Robot-Centric Error
            double currentHeadingRad = pose.getHeading();
            double forward = xError * Math.cos(-currentHeadingRad) - yError * Math.sin(-currentHeadingRad);
            double strafe = xError * Math.sin(-currentHeadingRad) + yError * Math.cos(-currentHeadingRad);

            //P-Control
            double forwardPower = forward * DRIVE_KP;
            double strafePower = strafe * STRAFE_KP;
            double turnPower = headingError * HEADING_KP;

            //Normalized and Clipped Powers
            double driveScale = Math.max(Math.abs(forwardPower), Math.abs(strafePower));
            if (driveScale > maxSpeed) {
                forwardPower = (forwardPower / driveScale) * maxSpeed;
                strafePower = (strafePower / driveScale) * maxSpeed;
            }

            double lf = forwardPower + strafePower + turnPower;
            double rf = forwardPower - strafePower - turnPower;
            double lb = forwardPower - strafePower + turnPower;
            double rb = forwardPower + strafePower - turnPower;

            double max = Math.max(Math.abs(lf), Math.max(Math.abs(rf), Math.max(Math.abs(lb), Math.abs(rb))));
            if (max > 1.0) {
                lf /= max; rf /= max; lb /= max; rb /= max;
            }
            driveRobotCentric(strafePower, forwardPower, turnPower);
        }

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);*/
    }



    public Rotation2d getCurrentHeading() {
        return drive.pose.heading;
    }

    public boolean isFrontDistance(){
        return front_distance;
    }

    public MecaTank(HardwareMap hardwareMap, Telemetry telemetry, ElapsedTime timer){
        //this(hardwareMap, telemetry);
        this.timer = timer;
    }
    public void setDistanceType(boolean front){
        this.front_distance = front;
    }

    public void mountFrontDistance(Distance distance){
        update_distance = false;
        this.distance = distance;
    }
    public void mountRearDistance(Distance distance){
        update_distance = false;
        this.rear_distance = distance;
    }
    private double sameSignSqrt(double number) {
        return Math.copySign(Math.sqrt(Math.abs(number)), number);
    }

    // ===========================================================================================
    //  SMOOTH MECANUM DRIVE
    // ===========================================================================================
    //  Additive. The original setDrivePowers(y, y, lt, rt) below is untouched, so the nine other
    //  opmodes that call it are unaffected.
    //
    //  Every sign is preserved exactly. The original negations survive verbatim:
    //      L = f(-left_stick_y)   R = f(-right_stick_y)
    //      S = f(-left_trigger) + f(right_trigger)
    //  and the wheel mixing below reduces to the original assignments in every case the original
    //  handled - proven case by case:
    //      pure sticks (S=0) : FL=BL=L, FR=BR=R          matches the tank branch
    //      left trigger only : FL=+s, BL=-s, FR=-s, BR=+s  matches the left_strafe branch
    //      right trigger only: FL=-s, BL=+s, FR=+s, BR=-s  matches the right_strafe branch
    //  The difference is that they now SUM instead of the trigger branches returning early, so
    //  diagonal motion becomes possible for the first time.
    // ===========================================================================================

    /** Stick travel ignored around centre, then rescaled so output still starts at 0. */
    public static double DRIVE_DEADBAND = 0.02;
    public static double TRIGGER_DEADBAND = 0.05;

    /**
     * Response curve blend: out = k*x^3 + (1-k)*x.
     *
     * Replaces sameSignSqrt, which EXPANDED small inputs (sqrt(0.1) = 0.32, so a 10% nudge asked
     * for 32% power) and made low-speed control twitchy. The cubic blend compresses the bottom of
     * the range for fine control while still reaching 1.0 at full deflection.
     */
    public static double CURVE_K = 0.53;

    /**
     * Strafe multiplier. Mecanum loses ~30-40% of its lateral authority to roller geometry, so an
     * uncorrected diagonal drifts toward the forward axis. Only bites on combined motion - a pure
     * strafe is already commanding full power and gets normalised straight back down.
     */
    public static double LATERAL_GAIN = 1.5;

    /**
     * Acceleration limit in command units per second, used when a command is growing in magnitude.
     * Unchanged - this is the number that was already tuned for feel.
     */
    public static double ACCEL_LIMIT = 3.0;

    // ---- Belt-drive protection ------------------------------------------------------------------
    //
    // A toothed belt transmits torque through a handful of teeth in mesh. Its weak point is not
    // steady load, it is a fast CHANGE of load, and the worst change of all is a reversal: the
    // slack side of the belt becomes the tight side, the backlash in the pulleys takes up all at
    // once, and for a few milliseconds every bit of that torque lands on the tooth flanks. If the
    // peak beats what the teeth can carry, the belt ratchets a tooth - that is the grinding noise.
    //
    // The same instant is a current spike. Commanding reverse while the robot is still rolling
    // forward puts the supply voltage and the motor's back-EMF in series across the windings, so
    // the current approaches stall current on all four motors at once. That is the voltage sag, and
    // the hub's current limiting is the brief slowdown that follows.
    //
    // Software cannot make a belt stronger. What it can do is stop the command from asking for the
    // torque step in the first place, which is what everything below does.

    /**
     * Deceleration limit in command units per second - how fast a command may SHRINK.
     *
     * Previously deceleration was not limited at all, on the theory that slowing down is always
     * safe. For a geared or chain drive that is true. For a BELT drive it is not: dropping the
     * command quickly while the robot is still moving hands the load over to the robot's own
     * inertia back-driving the motor, which flips which face of each belt tooth is carrying, and
     * does it in one loop. Limiting it costs almost nothing in feel and removes a torque reversal
     * from every single stick release.
     *
     * Higher than ACCEL_LIMIT on purpose. Shedding torque is still gentler than applying it, and
     * making stops sluggish is a good way to get a driver to turn this off.
     */
    public static double DECEL_LIMIT = 3.5;

    /**
     * Rate limit in command units per second while a command is CROSSING ZERO, i.e. genuinely
     * reversing direction.
     *
     * Kept separate from ACCEL_LIMIT because a reversal is not the same event as a standing start.
     * From rest the motor sees supply voltage alone; reversing while rolling, it sees supply plus
     * back-EMF, so roughly twice the current and roughly twice the torque step for the same
     * commanded change. Lower this first if the grinding persists.
     */
    public static double REVERSAL_LIMIT = 3.0;

    /**
     * How long the command is pinned at exactly zero on the way through a reversal, MILLISECONDS.
     *
     * This is the specific anti-tooth-skip measure. Ramping smoothly through zero still means the
     * belt goes from loaded one way to loaded the other with no unloaded interval, so the backlash
     * is taken up while torque is already being applied. Pausing at zero lets the belt go slack,
     * the pulley backlash settle, and the back-EMF decay, before any torque is applied the other
     * way.
     *
     * 40 ms is about two control loops - long enough to unload, short enough that a driver cannot
     * feel it. Set to 0 to disable. Raise it before lowering REVERSAL_LIMIT if the noise is a
     * distinct single click rather than a sustained rasp.
     */
    public static double REVERSAL_DWELL_MS = 40.0;

    /**
     * Hard cap on how fast any single WHEEL's motor power may change, power units per second.
     * Zero or negative disables it.
     *
     * The three limits above act on the chassis axes, which is right for preserving the commanded
     * direction but leaves a gap: a wheel power is a SUM of those axes, so two axes each moving
     * within their own limits can still swing one wheel much faster than either. Holding forward at
     * +0.2 and snapping turn to +0.8 reverses the right-hand wheels without either axis ever
     * changing sign. This is the backstop that catches those combinations, and it sits on the final
     * motor powers, which is the quantity that actually sets motor current.
     *
     * Applied as a UNIFORM scaling of all four wheel deltas rather than per wheel. Clamping wheels
     * individually would change the ratio between them, which is a change of driving DIRECTION
     * mid-transient; scaling the whole step keeps the robot moving the way the driver asked and
     * only slows how fast it gets there.
     *
     * Deliberately looser than the axis limits so it only bites on genuine combined transients and
     * stays out of the way of normal driving.
     */
    public static double WHEEL_POWER_SLEW = 20.0; // Previously 12.0

    /**
     * Whether the wheel-power backstop stays active while the override button is held.
     *
     * True by default, and that is a deliberate difference from the other limiters. Override exists
     * so a driver can shove in a pushing match without the accel limiter fighting them, which is
     * about FEEL. This one is about not shearing belt teeth, and a pushing match is exactly when
     * the drivetrain is most loaded. Set false to restore the old all-or-nothing behaviour.
     */
    public static boolean WHEEL_SLEW_DURING_OVERRIDE = false;

    /** Scaling while the precision button is held. */
    public static double PRECISION_SCALE = 0.35;

    /** Feedforward velocity model on/off. Off = raw normalised power, like the original. */
    public static boolean USE_FEEDFORWARD = true;

    /** Cap on commanded wheel speed, in/s. 0 = use whatever the battery can currently deliver. */
    public static double MAX_VEL_IN_S = 0.0;

    /**
     * Band over which PARAMS.kS is ramped in, instead of being applied as a step at zero.
     *
     * feedforwardPower() adds the full kS (0.763 V) to every nonzero command, so a 0.005 command
     * used to leave as ~0.06 motor power - a 12x amplification, and a discontinuity right at the
     * zero crossing. That step is what makes small corrections buzz and hunt.
     *
     * A hard cutoff was the first attempt at this and it was wrong: it created a dead zone that
     * silently swallowed every heading-hold correction under ~3 degrees of error, which is most of
     * them. Ramping instead removes the step WITHOUT creating a dead zone - small commands still
     * produce small, proportional, continuous output.
     */
    public static double FF_KS_RAMP = 0.06;

    // --- Features whose SIGN cannot be verified without driving the robot. Default OFF. --------
    /**
     * Holds heading when there is no turn input. HEADING_HOLD_SIGN must match your robot's
     * rotation convention or the robot will spin up instead of correcting.
     *
     * TO FIND THE SIGN: enable heading hold, lift the robot's wheels off the ground, and twist the
     * chassis by hand. The wheels should spin in the direction that would UNDO your twist. If they
     * fight to continue it, flip HEADING_HOLD_SIGN to -1.
     */
    public static boolean HEADING_HOLD = false;
    public static double HEADING_HOLD_KP = 0.6;
    public static double HEADING_HOLD_SIGN = -1.0;

    /**
     * Damping term, acting on MEASURED angular velocity rather than a differenced error, so it
     * carries no numerical-derivative noise. A P-only hold on a chassis with backlash and stiction
     * limit-cycles: the error builds until P beats stiction, the robot lurches, overshoots, repeats.
     * This is what stops the side-to-side hunting while the sticks are untouched.
     *
     * Raise until the hunting stops. Too high and the hold feels sticky//notchy when pushed.
     */
    public static double HEADING_HOLD_KD = 0.07;

    /** Heading errors under this are treated as zero, so the hold stops chasing sub-degree noise. */
    public static double HEADING_HOLD_DEADBAND_DEG = 1.0;

    /** Ceiling on the hold's turn command, so a large error cannot slam the chassis around. */
    public static double HEADING_HOLD_MAX = 0.35;

    /**
     * rad/s below which the chassis counts as "done rotating".
     *
     * THIS IS THE FIX FOR THE SNAP-BACK. The old code latched the setpoint the instant the turn
     * stick crossed its deadband, while the robot was still coasting through the rest of the turn.
     * It then dutifully dragged the robot back to that mid-coast heading - which is exactly the
     * "always turns back a little after a turn" symptom. Now the setpoint is only captured once
     * the chassis has actually stopped, so it latches wherever the robot really ended up.
     *
     * 0.15 rad/s is about 8.6 deg/s. Raise it if the hold takes too long to re-engage; lower it if
     * it still latches early and pulls back.
     */
    public static double HEADING_SETTLE_DEG = 1.5;

    /** How long the heading must stay inside that band before latching. */
    public static double HEADING_SETTLE_MS = 120.0;

    /**
     * |turn| below this counts as the driver having let go of rotation.
     *
     * Raised off the old hard-coded 0.02 because DRIVE_DEADBAND is now 0.02 too, and a gamepad
     * stick that rests slightly off centre can shape up to a turn command right around 0.02 - which
     * would read as "driver is still turning" forever and block the latch permanently.
     */
    public static double HEADING_HOLD_TURN_RELEASE = 0.05;

    /**
     * Low-pass weight retained on the previous angular-rate estimate. Higher = smoother but laggier.
     *
     * This filters the POSE-DERIVED rate, which is now telemetry-only. It is not used by the settle
     * gate, and that is the whole point of the current design:
     *
     * pose.heading is a STAIRCASE, not a smooth signal. The BNO055 reports yaw at 1/16 degree
     * (0.0011 rad) and updates internally around 100 Hz, at or below the loop rate, so consecutive
     * reads frequently return the identical value and then jump a step or two. Differentiating that
     * turns a single two-LSB step into 0.22 rad/s over a 10 ms dt. Gating "has the chassis stopped"
     * on that derivative meant quantization steps read as motion, every step reset the settle
     * timer, the timer never reached its threshold, and the setpoint never latched - which is why
     * heading hold did nothing at all.
     *
     * The settle gate now measures heading DISPLACEMENT over a window instead. Being an integral it
     * averages quantization noise out rather than amplifying it.
     */
    public static double ANGVEL_FILTER = 0.7;

    /**
     * Sanity ceiling on the differentiated rate, rad/s. Anything above this is treated as a pose
     * discontinuity - a stale sample after a toggle, or a setPoseEstimate() jump - and discarded
     * rather than smeared through the filter. 4*PI is far faster than any FTC chassis spins.
     */
    public static double ANGVEL_SANE_MAX = 12.6;

    /** Rotates the (forward, strafe) command into field frame. Same sign caveat as above. */
    public static boolean FIELD_CENTRIC = false;
    public static double FIELD_CENTRIC_SIGN = -1.0;

    /**
     * Keeps the robot travelling in a straight FIELD-frame line while it rotates underneath.
     *
     * Without this, "strafe" is robot-relative: hold a strafe trigger and spin, and the travel
     * direction spins with the robot, so you trace an arc instead of a line. This latches the
     * field direction of the translation command when the driver starts translating, then
     * counter-rotates the robot-frame command every loop so that field direction is held.
     *
     * Rotation is completely unaffected - the turn axis is never touched here. That is the point:
     * translate straight and spin at the same time.
     *
     * Redundant when FIELD_CENTRIC is on (that already locks translation to the field), so it is
     * skipped in that case rather than double-rotating.
     *
     * SIGN: if strafing while turning curves HARDER instead of going straight, flip the sign to -1.
     */
    public static boolean TRANSLATION_HOLD = false;
    public static double TRANSLATION_HOLD_SIGN = -1.0;
    /** Translation magnitude that counts as "the driver is asking to move" and latches the frame. */
    public static double TRANSLATION_HOLD_MIN = 0.05;

    /**
     * Desaturation policy for when translation + rotation together ask for more than a wheel has.
     *
     * false = the original uniform normalisation. It preserves the translation:rotation RATIO but
     * scales both down, so adding turn slows your strafe.
     *
     * true = reserve TURN_RESERVE of wheel authority for rotation, then give translation every bit
     * of what is left. Your strafe speed stops collapsing the moment you add turn.
     */
    public static boolean PRESERVE_TRANSLATION = true;

    /**
     * Wheel authority always kept back for rotation, 0..1. Direct trade against strafe speed.
     *
     * Worked example, full strafe (1.5 after LATERAL_GAIN) plus half turn:
     *   uniform normalisation -> strafe 0.71, turn 0.29
     *   TURN_RESERVE = 0.25   -> strafe 0.75, turn 0.25
     *   TURN_RESERVE = 0.15   -> strafe 0.85, turn 0.15
     * Lower it if you want the strafe to stay fast; raise it if you cannot turn hard enough while
     * strafing. 0 would mean no rotation at all at full translation.
     */
    public static double TURN_RESERVE = 0.15; // Previously 0.25

    /**
     * Traction control. Compares commanded ground speed against what the odometry pods actually
     * measure; if the wheels are being asked for far more than the robot is doing, the command is
     * pulled back until it hooks up. Magnitude-only, so it carries no sign risk - but it does need
     * updatePoseEstimate() called every loop.
     */
    public static boolean TRACTION_CONTROL = false;
    /** Measured/commanded ratio below which we call it slip. */
    public static double SLIP_RATIO = 0.55;
    /** Don't judge slip below this commanded speed (in/s) - noise dominates down there. */
    public static double SLIP_MIN_SPEED = 10.0;

    public static double DRIVE_VOLTAGE_REFRESH_MS = 250.0;

    // --- state ---------------------------------------------------------------------------------
    private final ElapsedTime driveTimer = new ElapsedTime();
    /**
     * Rate-limiter state for one chassis axis: the last command issued, plus any zero-dwell still
     * owed. Per axis because forward, strafe and turn reverse independently.
     */
    private static final class AxisLimiter {
        double prev = 0.0;
        double dwellRemainingS = 0.0;
        /** Sign the axis was travelling in when the dwell began; 0 when no dwell is running. */
        double dwellFromSign = 0.0;
    }

    private final AxisLimiter limForward = new AxisLimiter();
    private final AxisLimiter limStrafe = new AxisLimiter();
    private final AxisLimiter limTurn = new AxisLimiter();

    /** Last motor powers actually written, for the wheel-level backstop. */
    private double prevFl = 0, prevBl = 0, prevFr = 0, prevBr = 0;

    /** Telemetry only: true on any loop where a limiter actually held the command back. */
    private boolean axisLimitActive = false;
    private boolean wheelLimitActive = false;
    private double headingSetpoint = 0;
    private boolean headingLatched = false;
    private double slipScale = 1.0;

    /**
     * Field-centric reference, kept SEPARATE from headingSetpoint.
     *
     * These used to be the same field, which was a real bug: heading hold WRITES the setpoint every
     * time the driver releases the turn stick, and field centric READS it. So with both enabled,
     * every turn release silently re-zeroed the field-centric frame and "forward" quietly changed
     * meaning mid-match.
     */
    private double fieldCentricRef = 0;

    /** Latched field direction of the STRAFE axis for TRANSLATION_HOLD. */
    private double translationRef = 0;
    private boolean translationLatched = false;

    private final ElapsedTime headingSettleTimer = new ElapsedTime();
    private double lastHeadingCorrection = 0;

    // Differentiated heading rate - telemetry only, see ANGVEL_FILTER.
    private double headingRate = 0;
    private double prevHeadingSample = 0;
    private boolean headingRateInit = false;

    /** Heading the settle window is currently measured against. */
    private double headingSettleAnchor = 0;
    /** Why the hold is or is not acting, for telemetry. */
    private String lastHoldState = "OFF";

    private com.qualcomm.robotcore.hardware.VoltageSensor driveVoltageSensor = null;
    private double cachedDriveVoltage = 12.0;
    private final ElapsedTime driveVoltageTimer = new ElapsedTime();
    private HardwareMap hardwareMapRef = null;

    // last computed values, telemetry only
    private double lastForward, lastStrafe, lastTurn, lastCommandedSpeed;

    /**
     * Smooth mecanum drive. Pass the SAME four values you pass to setDrivePowers().
     *
     * @param precision hold-to-slow
     * @param override  bypass the acceleration limiter and traction control (pushing matches)
     */
    public void setDrivePowersSmooth(double left_stick_y, double right_stick_y,
                                     double left_trigger, double right_trigger,
                                     boolean precision, boolean override) {

        double dt = beginSmoothDrive();

        // 1. Shape the inputs. Same negations as the original, different curve.
        double L = shapeInput(-left_stick_y, DRIVE_DEADBAND);
        double R = shapeInput(-right_stick_y, DRIVE_DEADBAND);
        double S = shapeInput(-left_trigger, TRIGGER_DEADBAND)
                 + shapeInput(right_trigger, TRIGGER_DEADBAND);

        // 2. Tank pair -> chassis axes. Exactly invertible: L = forward+turn, R = forward-turn.
        double forward = (L + R) / 2.0;
        double turn = (L - R) / 2.0;
        double strafe = S;   // LATERAL_GAIN is applied in step 3c, AFTER any frame rotation

        smoothDriveCore(forward, turn, strafe, dt, precision, override);
    }

    /**
     * ARCADE input mapping: LEFT stick translates, RIGHT stick turns. The conventional layout for
     * field-centric driving, and the one the drivers asked for.
     *
     * Everything downstream of the sticks is IDENTICAL to {@link #setDrivePowersSmooth} - the same
     * input curve, the same field-centric rotation, the same strafe hold, traction control,
     * acceleration limiter and voltage-compensated feedforward. Only the three numbers fed in at
     * the top differ, which is the whole point: the tank mapping stays available and unchanged for
     * anything already tuned against it.
     *
     * The triggers are NOT read here. Strafe comes from the left stick's X axis instead, so the
     * triggers are free for other bindings.
     *
     * @param left_stick_x  strafe, raw stick units; stick RIGHT is positive
     * @param left_stick_y  forward, raw stick units; stick UP is NEGATIVE, as the SDK reports it
     * @param right_stick_x turn, raw stick units; stick RIGHT is positive
     * @param precision     hold-to-slow
     * @param override      bypass the acceleration limiter and traction control
     */
    public void setDrivePowersSmoothArcade(double left_stick_x, double left_stick_y,
                                           double right_stick_x,
                                           boolean precision, boolean override) {

        double dt = beginSmoothDrive();

        // Shaped with the same curve and deadband as the tank path, so the feel matches.
        // The Y negation matches the tank path: the SDK reports stick UP as negative.
        double forward = shapeInput(-left_stick_y, DRIVE_DEADBAND);
        double strafe  = ARCADE_STRAFE_SIGN * shapeInput(left_stick_x, DRIVE_DEADBAND);
        double turn    = ARCADE_TURN_SIGN * shapeInput(right_stick_x, DRIVE_DEADBAND);

        smoothDriveCore(forward, turn, strafe, dt, precision, override);
    }

    /**
     * Sign flips for the arcade mapping, unitless, +1 or -1.
     *
     * These exist for the same reason FIELD_CENTRIC_SIGN and HEADING_HOLD_SIGN do: the chassis
     * convention cannot be confirmed without driving the robot. If the robot strafes the wrong way
     * when the left stick goes right, flip ARCADE_STRAFE_SIGN. If it turns the wrong way when the
     * right stick goes right, flip ARCADE_TURN_SIGN. Both are dashboard-editable, so this is a
     * five-second fix on the field rather than a rebuild.
     */
    public static double ARCADE_STRAFE_SIGN = 1.0;
    public static double ARCADE_TURN_SIGN = 1.0;

    /**
     * Forward-axis flip at the wheel mix, +1 or -1. +1 on the turret robot (motor directions: right
     * REVERSE, left FORWARD; MecanumDrive.DRIVE_SIDES_SWAPPED = false). It was -1 only to undo the old
     * robot's swapped left/right motor ports. Applies to setDrivePowersSmooth / ...SmoothArcade.
     */
    public static double DRIVE_FORWARD_SIGN = 1.0;

    /**
     * TEMPORARY full-speed mode for drive testing. Per instance on purpose, not a static: a static
     * would leak into every opmode run after driveTesting until the app restarts.
     *
     * While on:
     *  - the stick response is LINEAR. The cubic curve shaped each axis separately, so a full
     *    diagonal push (about 0.7 per axis) came out near 0.5 per axis - diagonals ran slow.
     *  - the axis acceleration/deceleration/reversal limiters are bypassed, exactly as if the
     *    override button were held, so the robot gets to speed as fast as the motors allow.
     *  - the wheel-power slew (WHEEL_POWER_SLEW, 0 to full in ~0.125 s) STAYS, because the motors
     *    cannot bring the robot to top speed that fast anyway: it smooths the current step for the
     *    belts without costing measurable speed.
     */
    private boolean fullSpeed = false;

    public void setFullSpeed(boolean on) {
        fullSpeed = on;
    }

    /** Shared loop-timing step for both input mappings. Returns the clamped loop dt, seconds. */
    private double beginSmoothDrive() {
        double dt = driveTimer.seconds();
        driveTimer.reset();
        if (dt <= 0) dt = 0.001;
        if (dt > 0.1) dt = 0.1;   // a breakpoint must not let the slew jump
        return dt;
    }

    /**
     * Everything after the sticks: field-centric rotation, strafe hold, mecanum kinematics,
     * traction control, the acceleration limiter and the feedforward.
     *
     * Extracted verbatim out of setDrivePowersSmooth so that the tank and arcade entry points are
     * guaranteed to behave identically rather than merely looking like they do. Nothing in here
     * was changed by the extraction.
     *
     * @param forward  chassis forward command, shaped, -1..1
     * @param turn     chassis turn command, shaped, -1..1
     * @param strafe   chassis strafe command, shaped, -1..1, positive to the RIGHT
     * @param dt       loop time, seconds
     */
    private void smoothDriveCore(double forward, double turn, double strafe, double dt,
                                 boolean precision, boolean override) {

        override |= fullSpeed;
        double heading = drive.pose.heading.toDouble();

        // Updated unconditionally, every loop, so the derivative never sees a stale gap when a
        // feature is toggled on mid-match.
        double angVel = updateHeadingRate(heading, dt);

        // 3a. Field centric (optional). Needs updatePoseEstimate() to have run this loop.
        if (FIELD_CENTRIC) {
            double h = FIELD_CENTRIC_SIGN * (heading - fieldCentricRef);
            double cos = Math.cos(-h), sin = Math.sin(-h);
            double fRot = forward * cos - strafe * sin;
            double sRot = forward * sin + strafe * cos;
            forward = fRot;
            strafe = sRot;
        }

        // 3b. Strafe hold - holds the FIELD direction of the TRIGGER STRAFE AXIS ONLY while the
        //     chassis rotates under it, so strafe-plus-turn traces a straight line, not an arc.
        //
        //     ONLY the strafe axis, and that restriction is the whole point. The first version of
        //     this held the entire translation vector, stick forward included, and that was wrong:
        //     the sticks are a TANK pair, so their forward is inherently ROBOT-relative. Coming out
        //     of a turn into a forward push, the reference latched while the chassis was still
        //     rotating, and every further degree of rotation got counter-rotated into the command -
        //     which is exactly why straight forward came out as a diagonal. Stick forward is never
        //     touched by the hold now, so it is robot-relative no matter what the chassis is doing.
        //
        //     At latch the strafe command is the robot-frame vector (0, S). Once the chassis has
        //     rotated by d, reproducing that same FIELD vector in the new robot frame means
        //     rotating (0, S) by -d, giving (S*sin d, S*cos d) - so a held strafe legitimately
        //     acquires a forward component. Identical rotation form and sign convention to before,
        //     so TRANSLATION_HOLD_SIGN keeps whatever value you already validated.
        //
        //     Skipped under FIELD_CENTRIC, which already locks translation to the field frame;
        //     running both would rotate the command twice.
        //
        //     No auto-release past a quarter turn on purpose. Beyond 90 degrees the held vector is
        //     mostly forward and beyond 180 it reverses, which is CORRECT for holding a field line;
        //     releasing at a threshold would instead inject a 90-degree jump in travel direction.
        //     Let go of the trigger to re-reference.
        double strafeHoldForward = 0;
        if (TRANSLATION_HOLD && !FIELD_CENTRIC && Math.abs(strafe) >= TRANSLATION_HOLD_MIN) {
            if (!translationLatched) {
                translationRef = heading;    // capture the field direction we set off in
                translationLatched = true;
            }
            double d = heading - translationRef;
            while (d > Math.PI) d -= 2 * Math.PI;
            while (d <= -Math.PI) d += 2 * Math.PI;

            double h = TRANSLATION_HOLD_SIGN * d;
            strafeHoldForward = strafe * Math.sin(h);
            strafe            = strafe * Math.cos(h);
        } else {
            translationLatched = false;
        }

        // 3c. Lateral gain, on the robot-frame LATERAL component only - that is the axis mecanum
        //     rollers actually lose authority on. The forward component the hold injects is a
        //     forward command and must not be scaled by a strafe correction factor, which is why
        //     it is added after.
        strafe *= LATERAL_GAIN;
        forward += strafeHoldForward;

        // 4. Heading hold (optional). COMPUTED here, but deliberately not applied until after the
        //    slew in step 6 - see the note there.
        double headingCorrection = 0;
        if (HEADING_HOLD) {
            if (Math.abs(turn) > HEADING_HOLD_TURN_RELEASE) {
                // Driver owns rotation. Anchor here so the settle window starts from this heading.
                headingLatched = false;
                headingSettleAnchor = heading;
                headingSettleTimer.reset();
                lastHoldState = "driver turning";
            } else if (!headingLatched) {
                // Settle test by DISPLACEMENT, not by a differentiated rate. The chassis counts as
                // stopped once the heading has stayed inside a small band for HEADING_SETTLE_MS.
                // 1.5 degrees is ~24 LSB of yaw resolution, so quantization cannot trip it, while
                // any real coast-out of a turn leaves the band immediately - which is what still
                // prevents the setpoint being captured mid-coast and snapping back.
                double moved = heading - headingSettleAnchor;
                while (moved > Math.PI) moved -= 2 * Math.PI;
                while (moved <= -Math.PI) moved += 2 * Math.PI;

                if (Math.abs(moved) > Math.toRadians(HEADING_SETTLE_DEG)) {
                    headingSettleAnchor = heading;   // still moving - restart the window
                    headingSettleTimer.reset();
                    lastHoldState = "coasting";
                } else if (headingSettleTimer.milliseconds() >= HEADING_SETTLE_MS) {
                    headingSetpoint = heading;       // settled - lock in where we ACTUALLY ended up
                    headingLatched = true;
                    lastHoldState = "LATCHED";
                } else {
                    lastHoldState = "settling";
                }
            } else {
                double err = headingSetpoint - heading;
                while (err > Math.PI) err -= 2 * Math.PI;
                while (err <= -Math.PI) err += 2 * Math.PI;

                // Ignore sub-degree error so the hold is not permanently hunting for an exactness
                // the sensor cannot even resolve.
                if (Math.abs(err) < Math.toRadians(HEADING_HOLD_DEADBAND_DEG)) err = 0;

                // Damping runs on the GYRO rate, not the differentiated heading: a gyro is a direct
                // rate sensor, so it is neither quantization-limited nor noise-amplified the way a
                // numerical derivative of yaw is. d(err)/dt = -rate, hence the minus sign.
                // Left live even inside the error deadband - that is what damps a push.
                headingCorrection = HEADING_HOLD_SIGN
                        * (HEADING_HOLD_KP * err - HEADING_HOLD_KD * gyroRate());
                headingCorrection = Range.clip(headingCorrection, -HEADING_HOLD_MAX, HEADING_HOLD_MAX);
                lastHoldState = "holding";
            }
        } else {
            headingLatched = false;
            lastHoldState = "OFF";
        }
        lastHeadingCorrection = headingCorrection;

        // 5. Precision scaling. Driver commands only - the hold should hold just as firmly in
        //    precision mode as out of it.
        if (precision) {
            forward *= PRECISION_SCALE;
            strafe *= PRECISION_SCALE;
            turn *= PRECISION_SCALE;
        }

        // 6. Acceleration limit, applied on the chassis axes so the commanded DIRECTION is not
        //    distorted the way per-wheel limiting would distort it.
        axisLimitActive = false;
        wheelLimitActive = false;
        forward = slew(limForward, forward, dt, override);
        strafe = slew(limStrafe, strafe, dt, override);
        turn = slew(limTurn, turn, dt, override);

        // 6b. Heading hold goes on AFTER the slew, and after prev* has been stored.
        //
        //     Rate-limiting a feedback correction is pure phase lag inside the control loop, and
        //     phase lag is what turns a marginally-damped loop into an oscillating one. Storing it
        //     into prevTurn would be worse still - the correction would feed back into next loop's
        //     slew reference and integrate. Both were feeding the side-to-side hunting.
        turn += headingCorrection;

        // 7. Traction control.
        if (TRACTION_CONTROL && !override) {
            double vMax = commandedMaxVel();
            double commanded = Math.hypot(forward, strafe) * vMax;
            lastCommandedSpeed = commanded;
            double measured = getMeasuredVelocity();
            if (commanded > SLIP_MIN_SPEED && measured < commanded * SLIP_RATIO) {
                slipScale = Math.max(0.35, slipScale - 1.5 * dt);   // back off
            } else {
                slipScale = Math.min(1.0, slipScale + 1.0 * dt);    // recover
            }
            forward *= slipScale;
            strafe *= slipScale;
            turn *= slipScale;
        } else {
            slipScale = 1.0;
        }

        // 7b. Desaturate with translation priority.
        //
        //     The uniform normalisation in step 9 preserves the translation:rotation ratio, but
        //     that means adding turn scales your STRAFE down too - full strafe plus half turn came
        //     out as 0.71 strafe instead of 1.0. Here rotation is given a fixed reserve and
        //     translation gets everything else, so strafe speed no longer collapses when you turn.
        //
        //     max|wheel| = max(|f+s|, |f-s|) + |turn| exactly, which is what makes the headroom
        //     arithmetic below exact rather than approximate.
        if (PRESERVE_TRANSLATION) {
            double transMax = Math.max(Math.abs(forward + strafe), Math.abs(forward - strafe));
            double reserved = Math.min(Math.abs(turn), Range.clip(TURN_RESERVE, 0.0, 1.0));
            double transAllowed = 1.0 - reserved;
            if (transMax > transAllowed && transMax > 1e-9) {
                double k = transAllowed / transMax;
                forward *= k;
                strafe *= k;
                transMax = transAllowed;
            }
            // Whatever translation did not use goes back to rotation, so turning is unrestricted
            // whenever there is headroom for it.
            double headroom = Math.max(0.0, 1.0 - transMax);
            turn = Range.clip(turn, -headroom, headroom);
        }

        lastForward = forward;
        lastStrafe = strafe;
        lastTurn = turn;

        // 8. Mix. Reduces to the original wheel assignments - see the proof in the header above.
        //    DRIVE_FORWARD_SIGN is applied HERE, after the field-centric rotation and the holds, so
        //    everything above works in the robot's true frame and only the wheel output is flipped.
        double mixForward = DRIVE_FORWARD_SIGN * forward;
        double fl = mixForward + turn + strafe;
        double bl = mixForward + turn - strafe;
        double fr = mixForward - turn - strafe;
        double br = mixForward - turn + strafe;

        // 9. Normalise by the largest magnitude rather than clipping. Clipping would distort the
        //    commanded direction, so an over-driven diagonal would curve.
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                     Math.max(Math.max(Math.abs(fr), Math.abs(br)), 1.0));
        fl /= max; bl /= max; fr /= max; br /= max;

        // 10. Velocity feedforward -> power, against MEASURED battery voltage.
        if (USE_FEEDFORWARD) {
            fl = feedforwardPower(fl);
            bl = feedforwardPower(bl);
            fr = feedforwardPower(fr);
            br = feedforwardPower(br);
        }

        // 11. Belt-drive backstop on the FINAL motor powers. Last thing before the hardware, so
        //     nothing upstream - axis limits, heading hold, traction control, the feedforward -
        //     can route around it. Power is the right quantity to limit here because motor current,
        //     and therefore belt torque, follows the applied voltage directly.
        double[] wheels = {fl, bl, fr, br};
        limitWheelPowerRate(wheels, dt, override);

        frontLeft.setDrivePower(wheels[0] * MAX_DRIVE_SPEED);
        backLeft.setDrivePower(wheels[1] * MAX_DRIVE_SPEED);
        frontRight.setDrivePower(wheels[2] * MAX_DRIVE_SPEED);
        backRight.setDrivePower(wheels[3] * MAX_DRIVE_SPEED);
    }

    /**
     * Chassis yaw rate from the GYRO, rad/s, with the localizer's accumulated offset undone.
     *
     * TwoDeadWheelLocalizer.update() carries the FTC issue #617 workaround, which keeps a permanent
     * accumulator: whenever the reported yaw rate changes by more than PI rad/s between consecutive
     * loops it subtracts 2*PI from headingVelOffset, and never adds it back. A snappy tank turn or
     * a loop-time hiccup during one trips it, after which the reported rate carries a ~6.28 rad/s
     * bias for the rest of the opmode.
     *
     * Every offset it can accumulate is a whole multiple of 2*PI, so folding back into (-PI, PI]
     * recovers the true rate exactly wherever the hold cares about it - near zero - no matter how
     * many offsets have piled up. A genuinely fast spin past PI rad/s would fold to the wrong
     * value, but the damping term only acts once the hold is latched, which is already near rest.
     */
    private double gyroRate() {
        double r = getMeasuredAngVel();
        if (!Double.isFinite(r)) return 0.0;
        while (r > Math.PI) r -= 2 * Math.PI;
        while (r <= -Math.PI) r += 2 * Math.PI;
        return r;
    }

    /**
     * Chassis angular rate, rad/s, differentiated from pose.heading and low-passed.
     *
     * Used instead of the localizer's reported angVel because that value can be permanently
     * corrupted - see the ANGVEL_FILTER note. Must be called every loop so the derivative never
     * spans a stale gap.
     */
    private double updateHeadingRate(double heading, double dt) {
        if (!headingRateInit) {
            prevHeadingSample = heading;
            headingRateInit = true;
            return 0.0;
        }
        double d = heading - prevHeadingSample;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d <= -Math.PI) d += 2 * Math.PI;
        prevHeadingSample = heading;

        double raw = d / dt;
        // A pose discontinuity is not a rotation. Drop it rather than smear it through the filter.
        if (Math.abs(raw) > ANGVEL_SANE_MAX) return headingRate;

        headingRate = ANGVEL_FILTER * headingRate + (1.0 - ANGVEL_FILTER) * raw;
        return headingRate;
    }

    /** Deadband with rescale, then a cubic blend. Odd function, so sign is always preserved. */
    private double shapeInput(double x, double deadband) {
        double mag = Math.abs(x);
        if (mag < deadband) return 0.0;
        // Rescale so output resumes from 0 at the edge of the band instead of jumping.
        double scaled = (mag - deadband) / (1.0 - deadband);
        double k = fullSpeed ? 0.0 : CURVE_K;
        double curved = k * scaled * scaled * scaled + (1.0 - k) * scaled;
        return Math.copySign(curved, x);
    }

    /**
     * Rate-limits one chassis axis, with a separate limit for speeding up, slowing down and
     * reversing, plus a brief pause at zero on the way through a reversal.
     *
     * A reversal is handled as TWO moves, never one: drive the command to exactly zero, pause there
     * for REVERSAL_DWELL_MS, and only then build up in the new direction. Going straight through
     * zero in one ramp would mean the belt is loaded one way and then the other with no unloaded
     * interval between, so the pulley backlash gets taken up while torque is already applied - and
     * that is the moment a tooth skips.
     *
     * @param st     this axis's own state; updated in place
     * @param bypass the override button - skips limiting entirely and resyncs the state, so
     *               releasing override does not produce a jump from a stale reference
     */
    private double slew(AxisLimiter st, double target, double dt, boolean bypass) {
        if (bypass) {
            st.prev = target;
            st.dwellRemainingS = 0.0;
            st.dwellFromSign = 0.0;
            return target;
        }

        double prev = st.prev;
        double out;

        // A dwell in progress outranks everything else. It ends early if the driver changes their
        // mind and asks for the ORIGINAL direction again, because there is no reversal left to
        // protect against and holding zero would just feel like a dropout.
        if (st.dwellRemainingS > 0.0) {
            st.dwellRemainingS -= dt;

            // Compared against the direction the axis was travelling in when the dwell STARTED,
            // not against prev - prev is zero all the way through a dwell, so its sign carries no
            // information and comparing with it would make the dwell impossible to leave early.
            boolean wantsOldDirection = (target != 0.0)
                    && (Math.signum(target) == st.dwellFromSign);

            if (st.dwellRemainingS > 0.0 && !wantsOldDirection) {
                st.prev = 0.0;
                axisLimitActive = true;
                return 0.0;
            }
            st.dwellRemainingS = 0.0;
            st.dwellFromSign = 0.0;
            prev = 0.0;
        }

        // Strictly opposite signs, both non-zero: a real reversal, not a pass through zero.
        boolean reversing = (prev * target) < 0.0;

        if (reversing) {
            double step = Math.max(1e-9, REVERSAL_LIMIT) * dt;
            if (Math.abs(prev) <= step) {
                // Close enough to zero to land on it this loop. Stop here and start the dwell.
                out = 0.0;
                st.dwellRemainingS = Math.max(0.0, REVERSAL_DWELL_MS / 1000.0);
                st.dwellFromSign = Math.signum(prev);
            } else {
                out = prev - Math.copySign(step, prev);   // walk toward zero, never past it
            }
            axisLimitActive = true;
        } else {
            boolean decelerating = Math.abs(target) < Math.abs(prev);
            double limit = decelerating ? DECEL_LIMIT : ACCEL_LIMIT;
            double step = Math.max(1e-9, limit) * dt;
            double delta = target - prev;
            if (delta > step) {
                delta = step;
                axisLimitActive = true;
            } else if (delta < -step) {
                delta = -step;
                axisLimitActive = true;
            }
            out = prev + delta;
        }

        st.prev = out;
        return out;
    }

    /**
     * Caps how fast the four motor powers may change, as a backstop behind the per-axis limits.
     *
     * Scales the whole four-wheel step by one common factor instead of clamping wheels one by one.
     * That distinction matters: clamping individually changes the ratios between the wheels, which
     * is a change of driving direction partway through the transient, and the robot would visibly
     * veer while recovering. Scaling the step uniformly moves the command along the straight line
     * from where it was to where it was asked to go, so only the speed of the change is affected.
     *
     * @param w   the four powers, in place, as {fl, bl, fr, br}
     */
    private void limitWheelPowerRate(double[] w, double dt, boolean override) {
        if (WHEEL_POWER_SLEW <= 0.0 || (override && !WHEEL_SLEW_DURING_OVERRIDE)) {
            prevFl = w[0]; prevBl = w[1]; prevFr = w[2]; prevBr = w[3];
            return;
        }

        double step = WHEEL_POWER_SLEW * dt;
        double dFl = w[0] - prevFl, dBl = w[1] - prevBl;
        double dFr = w[2] - prevFr, dBr = w[3] - prevBr;

        double worst = Math.max(Math.max(Math.abs(dFl), Math.abs(dBl)),
                                Math.max(Math.abs(dFr), Math.abs(dBr)));

        if (worst > step && worst > 1e-9) {
            double k = step / worst;
            w[0] = prevFl + dFl * k;
            w[1] = prevBl + dBl * k;
            w[2] = prevFr + dFr * k;
            w[3] = prevBr + dBr * k;
            wheelLimitActive = true;
        }

        prevFl = w[0]; prevBl = w[1]; prevFr = w[2]; prevBr = w[3];
    }

    /** in/s the drivetrain can currently reach, from the feedforward model and live voltage. */
    private double commandedMaxVel() {
        double v = getDriveVoltage();
        double kVin = PARAMS.kV / PARAMS.inPerTick;      // volts per in/s
        double vMax = (v - PARAMS.kS) / kVin;
        if (MAX_VEL_IN_S > 0) vMax = Math.min(vMax, MAX_VEL_IN_S);
        return Math.max(1.0, vMax);
    }

    /**
     * Turns a normalised wheel command into motor power through the RoadRunner feedforward model.
     *
     * PARAMS.kS is in VOLTS and PARAMS.kV is volts per tick/s, so kV/inPerTick gives volts per
     * in/s. Dividing the result by live battery voltage is what makes a given stick position mean
     * the same ground speed at 11 V as at 13 V, and the kS term is what stops small commands from
     * buzzing without moving.
     */
    private double feedforwardPower(double cmd) {
        if (cmd == 0.0) return 0.0;
        double v = getDriveVoltage();
        double kVin = PARAMS.kV / PARAMS.inPerTick;
        double target = cmd * commandedMaxVel();          // in/s, signed

        // kS is ramped in across FF_KS_RAMP rather than applied as a step. Applying it whole meant
        // the power curve jumped from 0 to ~0.06 the instant the command left zero - a classic
        // limit-cycle driver, because the hold asks for a hair of turn, the wheels deliver 6%, the
        // robot overshoots and the hold reverses. Ramping keeps the curve continuous through zero
        // while still letting small commands through, which a hard cutoff did not.
        double kSScale = Math.min(1.0, Math.abs(cmd) / Math.max(1e-9, FF_KS_RAMP));
        double volts = Math.signum(cmd) * PARAMS.kS * kSScale + kVin * target;
        return Range.clip(volts / v, -1.0, 1.0);
    }

    /** Cached: getVoltage() is a LynxGetADC round trip that the bulk read does not cover. */
    private double getDriveVoltage() {
        if (driveVoltageSensor == null) {
            if (hardwareMapRef == null) return cachedDriveVoltage;
            driveVoltageSensor = hardwareMapRef.voltageSensor.iterator().next();
            cachedDriveVoltage = driveVoltageSensor.getVoltage();
            driveVoltageTimer.reset();
            return cachedDriveVoltage;
        }
        if (driveVoltageTimer.milliseconds() >= DRIVE_VOLTAGE_REFRESH_MS) {
            double v = driveVoltageSensor.getVoltage();
            if (v > 6.0) cachedDriveVoltage = v;   // ignore obviously bogus reads
            driveVoltageTimer.reset();
        }
        return cachedDriveVoltage;
    }

    /**
     * Sets the field-centric "forward" to an absolute FIELD heading, radians (the direction the
     * left stick's forward should drive), instead of whatever way the robot faces right now. TeleOp
     * calls it right after setting the pose from the last auto, so field-centric is correct from
     * the first loop with no re-zero. Heading hold / translation hold keep the current heading.
     */
    public void setFieldCentricForward(double fieldHeading) {
        fieldCentricRef = fieldHeading;
    }

    /**
     * Field heading, radians, that is "away from our drivers" (the red view's +y, 90 deg, turned
     * 180 for blue): the field-centric forward for an alliance.
     */
    public static double driverForwardHeading(boolean red) {
        return red ? Math.PI / 2 : -Math.PI / 2;
    }

    /** Re-zeroes every drive heading reference to the robot's current heading. */
    public void resetDriveHeading() {
        double h = drive.pose.heading.toDouble();
        headingSetpoint = h;
        fieldCentricRef = h;
        translationRef = h;
        headingSettleAnchor = h;
        headingLatched = false;
        translationLatched = false;
        headingSettleTimer.reset();
    }

    /**
     * Writes four wheel powers computed OUTSIDE the smooth-drive pipeline (e.g. an aim-assist
     * controller), still through the belt-drive backstop and still through the NGMotors.
     *
     * Going through the NGMotors is the important part. NGMotor.setDrivePower() caches the last
     * power and skips any write within its caching tolerance, so if a caller wrote the DcMotorEx
     * directly and then handed back to setDrivePowersSmooth*(), a smooth-drive command close to
     * the stale cached value would be skipped and the motor would keep running at the outside
     * caller's power. Routing every write through here keeps the cache, prevFl..prevBr and the loop
     * timer all describing what the motors are actually doing.
     *
     * @param fl front left power, -1..1, same sign convention as the smooth-drive mix
     */
    public void setWheelPowersGuarded(double fl, double bl, double fr, double br) {
        double dt = beginSmoothDrive();
        wheelLimitActive = false;
        double[] wheels = {
                Range.clip(fl, -1.0, 1.0), Range.clip(bl, -1.0, 1.0),
                Range.clip(fr, -1.0, 1.0), Range.clip(br, -1.0, 1.0)};
        limitWheelPowerRate(wheels, dt, false);

        frontLeft.setDrivePower(wheels[0] * MAX_DRIVE_SPEED);
        backLeft.setDrivePower(wheels[1] * MAX_DRIVE_SPEED);
        frontRight.setDrivePower(wheels[2] * MAX_DRIVE_SPEED);
        backRight.setDrivePower(wheels[3] * MAX_DRIVE_SPEED);
    }

    /**
     * Re-seeds the smooth-drive state after something else has been driving the chassis, so the
     * next setDrivePowersSmooth*() call continues from the robot's actual motion instead of from
     * whatever the axis limiters held before the hand-off.
     *
     * Without this, the axis limiters would still hold the last driver command from before the
     * hand-off and slew away from it (a lurch), and heading hold would still be latched to the old
     * heading and snap the robot back to it.
     *
     * @param robotVel measured ROBOT-frame velocity (RoadRunner convention: x forward, y left,
     *                 angVel CCW), in/s and rad/s - see {@link #getMeasuredRobotVelocity()}
     */
    public void resetSmoothDriveState(PoseVelocity2d robotVel) {
        double vMax = commandedMaxVel();
        double fwd = 0, strafe = 0, turn = 0;
        if (robotVel != null && robotVel.linearVel != null) {
            // Inverse of the mix in smoothDriveCore: a wheel command of 1 is vMax in/s at the
            // wheel. Strafe is positive RIGHT there, turn positive CLOCKWISE, and the mecanum
            // lateral multiplier scales how much wheel speed a given sideways speed needs.
            fwd = robotVel.linearVel.x / vMax;
            strafe = -drive.kinematics.lateralMultiplier * robotVel.linearVel.y / vMax;
            turn = -robotVel.angVel * drive.kinematics.trackWidth / (2.0 * vMax);
        }
        for (AxisLimiter lim : new AxisLimiter[]{limForward, limStrafe, limTurn}) {
            lim.dwellRemainingS = 0.0;
            lim.dwellFromSign = 0.0;
        }
        limForward.prev = Range.clip(fwd, -1.0, 1.0);
        limStrafe.prev = Range.clip(strafe, -1.0, 1.0);
        limTurn.prev = Range.clip(turn, -1.0, 1.0);

        double h = drive.pose.heading.toDouble();
        headingSettleAnchor = h;
        headingLatched = false;
        translationLatched = false;
        headingSettleTimer.reset();
        slipScale = 1.0;
    }

    /** Full measured robot-frame velocity from the last updatePoseEstimate(), RoadRunner convention. */
    public PoseVelocity2d getMeasuredRobotVelocity() {
        return measuredVelocity;
    }

    /** True when any feature that needs updatePoseEstimate() every loop is switched on. */
    public boolean smoothDriveNeedsPose() {
        return HEADING_HOLD || FIELD_CENTRIC || TRACTION_CONTROL || TRANSLATION_HOLD;
    }

    public void smoothDriveTelemetry() {
        telemetry.addData("Drive fwd", lastForward);
        telemetry.addData("Drive strafe", lastStrafe);
        telemetry.addData("Drive turn", lastTurn);
        telemetry.addData("Drive voltage", getDriveVoltage());
        // Watch these while provoking the grinding. If neither says ACTIVE at the moment it
        // happens, the command was never the problem and the fault is mechanical - go and check
        // belt tension and pulley set screws rather than turning these numbers down further.
        telemetry.addData("Belt guard", "axis %s   wheel %s",
                axisLimitActive ? "ACTIVE" : "-", wheelLimitActive ? "ACTIVE" : "-");
        telemetry.addData("Dwell (fwd/str/turn ms)", "%.0f / %.0f / %.0f",
                limForward.dwellRemainingS * 1000.0,
                limStrafe.dwellRemainingS * 1000.0,
                limTurn.dwellRemainingS * 1000.0);
        telemetry.addData("Drive vMax (in/s)", commandedMaxVel());
        telemetry.addData("Slip scale", slipScale);
        telemetry.addData("Heading (deg)", Math.toDegrees(drive.pose.heading.toDouble()));
        // Tuning aids for heading hold. "Hold latched" going false mid-turn and only coming back
        // once you have fully stopped is the settle gate doing its job.
        // Read "Hold state" FIRST when the hold misbehaves - it says exactly which branch it is
        // stuck in. Sitting on "driver turning" with your thumbs off the sticks means a resting
        // stick offset is above HEADING_HOLD_TURN_RELEASE. Sitting on "coasting" or "settling"
        // while the robot is visibly still means HEADING_SETTLE_DEG is tighter than the sensor
        // noise. "holding" with no visible effect is a gain problem, not a latching problem.
        telemetry.addData("Hold state", lastHoldState);
        telemetry.addData("Hold latched", headingLatched);
        telemetry.addData("Hold setpoint (deg)", Math.toDegrees(headingSetpoint));
        telemetry.addData("Hold correction", lastHeadingCorrection);
        telemetry.addData("Strafe hold latched", translationLatched);
        // Three views of rotation. "gyro" is what damping runs on. "pose deriv" is the numerical
        // derivative of yaw - expect it to look spiky, that is exactly why it no longer gates the
        // latch. "raw localizer" differing from "gyro" by a multiple of 6.28 means the issue #617
        // accumulator has tripped. If gyro and pose deriv have OPPOSITE signs while you turn,
        // negate HEADING_HOLD_KD.
        telemetry.addData("AngVel gyro (rad/s)", gyroRate());
        telemetry.addData("AngVel pose deriv (rad/s)", headingRate);
        telemetry.addData("AngVel raw localizer (rad/s)", getMeasuredAngVel());
    }
    private double getHeading() {
        return imu.get().getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
    private double[] rotateVector(double x, double y, double angle) {
        double cosA = Math.cos(angle);
        double sinA = Math.sin(angle);
        double xRotated = x * cosA - y * sinA;
        double yRotated = x * sinA + y * cosA;
        return new double[] {xRotated, yRotated};
    }
   public void forceExit(){
        force_exit = true;
   }
   void set_individual_powers(double fl_power, double fr_power, double bl_power, double br_power){
        frontRight.setDrivePower(fr_power);
        frontLeft.setDrivePower(fl_power);
        backLeft.setDrivePower(bl_power);
        backRight.setDrivePower(br_power);
    }
    public void setUseDeadwheel(boolean on){
        use_dead_wheel = on;
    }
    public double getDistance(){

        if(front_distance){
            return distance.getFilteredDist();
        }
        return rear_distance.getFilteredDist();
    }
    public double getLinearDeadwheel(){
        return (backLeft.getCurrentPosition() * PARAMS.inPerTick);
    }
    public void clearLinearDeadwheel(){
        backLeft.resetEncoder();
    }
    public void setDrivePowers(double left_stick_x, double left_stick_y, double right_stick_x) {
        double heading = getHeading();  // Get robot heading

        // Rotate joystick inputs for field-centric control
        double[] rotated = rotateVector(left_stick_x, left_stick_y, -heading);
        double x = rotated[0];
        double y = rotated[1];

        // Mecanum drive equations
        double frontLeftPower = y + x + right_stick_x;
        double frontRightPower = y - x - right_stick_x;
        double backLeftPower = y - x + right_stick_x;
        double backRightPower = y + x - right_stick_x;

        // Normalize powers so that no value exceeds 1
        double max = Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)));
        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // Apply the calculated power values to the motors
        frontLeft.setDrivePower(frontLeftPower * MAX_DRIVE_SPEED);
        frontRight.setDrivePower(frontRightPower * MAX_DRIVE_SPEED);
        backLeft.setDrivePower(backLeftPower * MAX_DRIVE_SPEED);
        backRight.setDrivePower(backRightPower * MAX_DRIVE_SPEED);
    }

    public void setDrivePowers(double left_stick_y, double right_stick_y, double left_trigger, double right_trigger){
//        if(auto_move){
//            return;
////            if(left_stick_y == 0 && right_stick_y == 0 && left_trigger == 0 && right_trigger == 0){
////                return;
////            }

        left_strafe = left_trigger != 0;
        right_strafe = right_trigger != 0;
        if (left_strafe) {
            double posPower = sameSignSqrt(left_trigger);
            double negPower = sameSignSqrt(-left_trigger);
            frontLeft.setDrivePower(negPower * MAX_DRIVE_SPEED);
            backRight.setDrivePower(negPower * MAX_DRIVE_SPEED);
            frontRight.setDrivePower(posPower * MAX_DRIVE_SPEED);
            backLeft.setDrivePower(posPower * MAX_DRIVE_SPEED);
            return;
        }
        if (right_strafe) {
            double posPower = sameSignSqrt(right_trigger);
            double negPower = sameSignSqrt(-right_trigger);
            frontLeft.setDrivePower(posPower * MAX_DRIVE_SPEED);
            backRight.setDrivePower(posPower * MAX_DRIVE_SPEED);
            frontRight.setDrivePower(negPower * MAX_DRIVE_SPEED);
            backLeft.setDrivePower(negPower * MAX_DRIVE_SPEED);
            return;
        }

        double leftPower = sameSignSqrt(-left_stick_y);
        double rightPower = sameSignSqrt(-right_stick_y);
        frontLeft.setDrivePower(leftPower * MAX_DRIVE_SPEED);
        backLeft.setDrivePower(leftPower * MAX_DRIVE_SPEED);
        frontRight.setDrivePower(rightPower * MAX_DRIVE_SPEED);
        backRight.setDrivePower(rightPower * MAX_DRIVE_SPEED);

    }

    public void currentDrawTelemetry(){
        telemetry.addData("frontLeft", frontLeft.getCurrent());
        telemetry.addData("frontRight", frontRight.getCurrent());
        telemetry.addData("backLeft", backLeft.getCurrent());
        telemetry.addData("backRight", backRight.getCurrent());
    }
    public void LivePIDToDistance(double distance){
        if (target != distance){
            previousError = 0;
            integral = 0;
            distance_to_target = distance - getDistance();
            starting_motion_profile_time = timer.time();
            starting_pos = getDistance();
            if (use_dead_wheel && !front_distance){
                distance_to_target *= -1;
            }
            clearLinearDeadwheel();
            motion_profile = !(Math.abs(distance_to_target) < 2);
        }
        fast_drive = false;
        auto_move = true;
        imu.get().resetYaw();
        targetHeading = getHeading();
        target = distance;
    }
    public void PIDToDistance(double distance){
        if (target != distance || !auto_move){
            previousError = 0;
            integral = 0;
            distance_to_target = distance - getDistance();
            starting_motion_profile_time = timer.seconds();
            starting_pos = getDistance();
            auto_move = true;
            fast_drive = false;
            if (use_dead_wheel && !front_distance){
                distance_to_target *= -1;
            }
            clearLinearDeadwheel();
            motion_profile = !(Math.abs(distance_to_target) < 2);
            imu.get().resetYaw();
            targetHeading = getHeading();
            target = distance;
        }
    }
    public void DrivePastDistance(double distance, double speed){
        if(target != distance) {
            fast_drive = true;
            auto_move = true;
            target = distance;
            fast_drive_direction = front_distance ? (getDistance() > distance) : (getDistance() < distance);
            fast_drive_speed = fast_drive_direction ? speed : -speed;

        }

    }



    @Override
    public void update() {
//        if(update_distance) {
//            distance.update();
//            rear_distance.update();
//        }
        trafficLight.update();


        if(force_exit){
            auto_move = false;
            force_exit = false;
            frontLeft.setDrivePower(0);
            backLeft.setDrivePower(0);
            backRight.setDrivePower(0);
            frontRight.setDrivePower(0);
        }
        // Declare variables outside of the loop for PID

        if (auto_move) {
            double currentHeading = getHeading();// Get current heading (yaw)
            telemetry.addData("Auto Drive Direction", fast_drive_direction);
            telemetry.addData("Auto Drive Front Distance", front_distance);
            telemetry.addData("Auto Drive Reading Distance Value", getDistance());
            telemetry.addData("Auto Drive Target", target);
            telemetry.addData("Auto Drive Speed", fast_drive_speed);
            telemetry.addData("Auto Drive Target Heading", targetHeading);
            telemetry.addData("Auto Drive Current Heading", currentHeading);
            if (fast_drive) {



                boolean completed = fast_drive_direction ? (front_distance ? (getDistance() < target) : (getDistance() > target)) : (front_distance ? (getDistance() > target) : (getDistance() < target));

                if (completed) {
                    fast_drive = false;
                    auto_move = false;
                    frontLeft.setDrivePower(0);
                    backLeft.setDrivePower(0);
                    backRight.setDrivePower(0);
                    frontRight.setDrivePower(0);
                    trafficLight.red(false);
                    trafficLight.green(true);
                    trafficLight.flashGreen(1, 1);
                } else {
                    trafficLight.red(true);
                    frontLeft.setDrivePower(fast_drive_speed );
                    frontRight.setDrivePower(fast_drive_speed );
                    backLeft.setDrivePower(fast_drive_speed );
                    backRight.setDrivePower(fast_drive_speed );
                }

            } else {
                if(use_dead_wheel) {
                    if(motion_profile){
                        error = Control.motionProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL, distance_to_target, timer.seconds() - starting_motion_profile_time) - getLinearDeadwheel();
                    }else{
                        error = distance_to_target - getLinearDeadwheel();
                    }
                }else {
                    if (motion_profile) {
                        error = (Control.motionProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL, distance_to_target, timer.seconds() - starting_motion_profile_time) + starting_pos) - getDistance();
                    } else {
                        error = target - getDistance();
                    }
                    error *= front_distance ? -1 : 1;
                }
                telemetry.addData("Auto Drive Error", error);

                double time_passed = timer.seconds() - time_stop;

                if (Math.abs(getDistance() - target) < 0.5) {
                    frontLeft.setDrivePower(0);
                    backLeft.setDrivePower(0);
                    backRight.setDrivePower(0);
                    frontRight.setDrivePower(0);
                    auto_move = false;
                    trafficLight.red(false);
                    trafficLight.green(true);
                    trafficLight.flashGreen(1, 1);

                    previousError = 0;  // Reset for future runs
                    integral = 0;       // Reset for future runs
                } else {
                    trafficLight.red(true);

                    double errorChange = (error - previousError);
                    currentFilterEstimate = (a * previousFilterEstimate) + (1 - a) * errorChange;
                    previousFilterEstimate = currentFilterEstimate;

                    integral += error * time_passed;
                    double derivative = currentFilterEstimate / time_passed;
                    double power = kP * error + kI * integral + kD * derivative;

                    power = Math.max(-0.5, Math.min(0.5, power));
                    power -= kF * Math.signum(error);

                    // Calculate heading correction
                    double headingError = currentHeading - targetHeading;
                    double headingCorrection = kP_heading * headingError +
                            kD_heading * (headingError - previousHeadingError) / time_passed;
                    previousHeadingError = headingError;

                    // Adjust motor powers for heading correction
                    frontLeft.setDrivePower(power + headingCorrection);
                    backLeft.setDrivePower(power + headingCorrection);
                    backRight.setDrivePower(power - headingCorrection);
                    frontRight.setDrivePower(power - headingCorrection);

                    previousError = error;
                    time_stop = timer.seconds();
                }
            }
        }

    }
    public void turnToAngle(double targetAngle, LinearOpMode opMode) {
        double currentAngle = getHeading();
        double angleDifference = getAngleDifference(targetAngle, currentAngle);

        // Proportional gain (tune this value)
        double kP = 0.014;
        double turnPower;

        // Use a loop to keep turning until the target is reached
        while (opMode.opModeIsActive() && Math.abs(angleDifference) > 1.0) { // Tolerance of 1 degree
            turnPower = angleDifference * kP;

            // Limit the power for controlled turning
            turnPower = Math.max(-0.8, Math.min(0.8, turnPower));

            // Apply power to motors for turning (tank turn in place)
            frontLeft.setPower(turnPower);
            backLeft.setPower(turnPower);
            frontRight.setPower(-turnPower);
            backRight.setPower(-turnPower);

            currentAngle = getHeading();
            angleDifference = getAngleDifference(targetAngle, currentAngle);

            // Optional: Add telemetry in your OpMode to tune kP
            // opMode.telemetry.addData("Angle Difference", angleDifference);
            // opMode.telemetry.update();
            telemetry.addData("heading: ", getHeading());
        }

        // Stop motors after reaching the target
        stopMotors();
    }


    // Helper method to calculate the shortest angle difference and normalize it
    private double getAngleDifference(double target, double current) {
        double difference = target - current;
        // Normalize angle to be between -180 and 180 degrees
        while (difference > 180) difference -= 360;
        while (difference <= -180) difference += 360;
        return difference;
    }

    // Helper method to stop all motors
    private void stopMotors() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
    public boolean isBusy(){
        return auto_move;
    }
    @Override
    public void telemetry() {
        //trafficLight.telemetry();;
//        distance.telemetry();
//        rear_distance.telemetry();
        telemetry.addData("Robot Heading", getHeading());
        telemetry.addData("Front Right Motor Power", frontRight.getPower());
        telemetry.addData("Front Left Motor Power", frontLeft.getPower());
        telemetry.addData("Back Right Motor Power", backRight.getPower());
        telemetry.addData("Back Left Motor Power", backLeft.getPower());
        telemetry.addData("MecaTank Perceived Distance", getDistance());

    }

    @Override
    public void init() {

    }

    public void setMaxPower(double v) {
        MAX_DRIVE_SPEED = v;
    }
}