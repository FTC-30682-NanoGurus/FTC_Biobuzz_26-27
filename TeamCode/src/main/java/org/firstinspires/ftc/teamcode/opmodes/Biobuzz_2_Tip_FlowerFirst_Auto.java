package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinMax;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2dDual;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.AllianceSelector;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveAutoKit;
import org.firstinspires.ftc.teamcode.library.NGAutoOpMode;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;

import org.firstinspires.ftc.teamcode.roadrunner.PoseStorage;

import java.util.Arrays;

@Config
@Autonomous(preselectTeleOp = BiobuzzTurretTeleOp.OPMODE_NAME)
public class Biobuzz_2_Tip_FlowerFirst_Auto extends NGAutoOpMode {
    public static double WALL_SET_DWELL_S = 0.40;
    public static double WALL_COLLECT_LEAD_S = 0.6;
    public static double FLOWER_TWO_APPROACH_IN = 10.0;
    public static double SHOT_SETTLE_MAX_S = 0.3;
    public static double preLoadVel = 770;
    public static double leftNearVel = 750;
    public static double leftShotBackVel = 735;

    @Override
    public void runOpMode() throws InterruptedException {

        double TRACK_WIDTH = MecanumDrive.PARAMS.inPerTick * MecanumDrive.PARAMS.trackWidthTicks;
        double LATERAL_MULT = MecanumDrive.PARAMS.inPerTick / MecanumDrive.PARAMS.lateralInPerTick;
        double MAX_WHEEL_VEL = 64;
        double MAX_PATH_ACCEL = 100;
        double MAX_WHEEL_ACCEL = 120;
        double MAX_LATERAL_ACCEL = 150;
        MecanumKinematics robotKinematics = new MecanumKinematics(TRACK_WIDTH, LATERAL_MULT);

        VelConstraint cornerVel = (robotPose, posePath, disp) -> {
            double curvature = posePath.get(disp, 3).position.drop(2).value().norm();
            return curvature < 1e-6 ? 1e9 : Math.sqrt(MAX_LATERAL_ACCEL / curvature);
        };
        VelConstraint turnRateVel = (robotPose, posePath, disp) -> {
            Rotation2dDual<Arclength> heading = posePath.get(disp, 3).heading;
            double headingCurvature = Math.abs(heading.real.get(0) * heading.imag.get(2) - heading.imag.get(0) * heading.real.get(2));
            return headingCurvature < 1e-9 ? 1e9 : Math.sqrt(MAX_WHEEL_ACCEL / (headingCurvature * TRACK_WIDTH));
        };
        VelConstraint maxVel = new MinVelConstraint(Arrays.asList(
                robotKinematics.new WheelVelConstraint(MAX_WHEEL_VEL),
                cornerVel,
                turnRateVel
        ));
        double INTAKE_ZONE_Y = -48;
        double INTAKE_VEL = 8;
        VelConstraint cornerIntakeVel = (robotPose, _path, _disp) -> {
            boolean inIntakeZone = robotPose.position.x.value() > 50.0 && robotPose.position.y.value() < INTAKE_ZONE_Y;
            return inIntakeZone ? INTAKE_VEL : 60;
        };
        VelConstraint maxIntakeVel = new MinVelConstraint(Arrays.asList(cornerIntakeVel, maxVel));

        AccelConstraint maxAccel = (robotPose, posePath, disp) -> {
            Vector2d travel = robotPose.heading.value().inverse().times(robotPose.position.drop(1).value());
            double turnPerInch = Math.abs(robotPose.heading.velocity().value());
            double wheelPerInch = Math.abs(travel.x) + LATERAL_MULT * Math.abs(travel.y) + turnPerInch * TRACK_WIDTH;
            double accel = Math.min(MAX_PATH_ACCEL, MAX_WHEEL_ACCEL / wheelPerInch);
            return new MinMax(-accel, accel);
        };

        Pose2d beginPose = new Pose2d(61, -14, Math.toRadians(180));
        initAuto(beginPose);

        Vector2d gardenEnd = new Vector2d(63, -65);

        Pose2d leftShot = new Pose2d(-52, -14, Math.toRadians(0));
        Pose2d leftShotBack = new Pose2d(-60, -14, Math.toRadians(0)); //-52
        Pose2d leftNear = new Pose2d(-58.5, -35.0, Math.toRadians(25.0));
        Pose2d flowerOne = new Pose2d(-57, -26.1, Math.toRadians(180)); //-59
        Pose2d flowerTwo = new Pose2d(22, -60, Math.toRadians(-90)); //-54
        Pose2d parkPose = new Pose2d(-49.5, -58, Math.toRadians(90));

        HiveAutoKit kit = new HiveAutoKit(drive, intake2_0, null, telemetry, maxVel, maxAccel,
                parkPose, leftShot, beginPose);

        telemetry.addLine("Preparing fastest routes...");
        telemetry.update();
        kit.prepareFromFlower(flowerTwo, leftNear);
        kit.prepare(leftNear, parkPose);
        kit.prepare(leftShotBack, parkPose);

        Action startToFlowerTwo = new SequentialAction(
                new ParallelAction(intake2_0.deployFlowerRamp(),
                        drive.actionBuilder(beginPose)
                                .setTangent(Math.toRadians(180))
                                .splineToSplineHeading(new Pose2d(28, -40, Math.toRadians(-90)), Math.toRadians(-170), maxVel, maxAccel)
                                .splineToConstantHeading(new Vector2d(flowerTwo.position.x, flowerTwo.position.y + FLOWER_TWO_APPROACH_IN), Math.toRadians(-90), maxVel, maxAccel)
                                .splineToConstantHeading(flowerTwo.position, Math.toRadians(-90), maxVel, maxAccel)
                                .build()),
                kit.collectFromFlowerPressed(BiobuzzRobotConstants.flowerCollectTime));

        Action flowerTwoToLeftNear = drive.actionBuilder(flowerTwo)
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(HiveAutoKit.flowerDepart(flowerTwo), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(10, -46, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(leftNear, Math.toRadians(165), maxVel, maxAccel)
                .build();

        Action leftNearToFlowerOne = new SequentialAction(
                new ParallelAction(intake2_0.deployFlowerRamp(),
                        drive.actionBuilder(leftNear)
                                .setTangent(Math.toRadians(20))
                                .splineToSplineHeading(HiveAutoKit.flowerStaging(flowerOne), Math.toRadians(180), maxVel, maxAccel)
                                .splineToConstantHeading(flowerOne.position, Math.toRadians(180), maxVel, maxAccel)
                                .build()),
                kit.collectFromFlowerPressed(BiobuzzRobotConstants.flowerCollectTime));

        Action backToShoot = kit.departFlower(drive.actionBuilder(flowerOne), flowerOne)
                .splineToSplineHeading(new Pose2d(leftShotBack.position.x + 1, leftShotBack.position.y - 3, leftShotBack.heading.toDouble()), Math.toRadians(120), maxVel, maxAccel)
                .splineToConstantHeading(leftShotBack.position, Math.toRadians(120), maxVel, maxAccel)
                .build();

        double F1_BLOCK_S = HiveAutoKit.motionTime(leftNearToFlowerOne) + HiveAutoKit.motionTime(backToShoot)
                + SHOT_SETTLE_MAX_S + BiobuzzRobotConstants.volleyS() + 0.3;

        Action wallFromBackToNear = wallLeg(leftShotBack, -60, true, gardenEnd, leftNear, parkPose, maxVel, maxIntakeVel, maxAccel);
        Action wallFromBackToPark = wallLeg(leftShotBack, -60, false, gardenEnd, leftNear, parkPose, maxVel, maxIntakeVel, maxAccel);
        Action wallFromNearToNear = wallLeg(leftNear, -30, true, gardenEnd, leftNear, parkPose, maxVel, maxIntakeVel, maxAccel);
        Action wallFromNearToPark = wallLeg(leftNear, -30, false, gardenEnd, leftNear, parkPose, maxVel, maxIntakeVel, maxAccel);
        double rollersFromBack = Math.max(0, HiveAutoKit.motionTime(toGarden(leftShotBack, -60, maxVel, maxAccel)) - WALL_COLLECT_LEAD_S);
        double rollersFromNear = Math.max(0, HiveAutoKit.motionTime(toGarden(leftNear, -30, maxVel, maxAccel)) - WALL_COLLECT_LEAD_S);
        double WALL_SHOOT_FROM_BACK_S = HiveAutoKit.motionTime(wallFromBackToNear) + BiobuzzRobotConstants.volleyS() + 0.3;
        double WALL_SHOOT_FROM_NEAR_S = HiveAutoKit.motionTime(wallFromNearToNear) + BiobuzzRobotConstants.volleyS() + 0.3;
        double WALL_PARK_FROM_BACK_S = HiveAutoKit.motionTime(wallFromBackToPark);
        double WALL_PARK_FROM_NEAR_S = HiveAutoKit.motionTime(wallFromNearToPark);

        Action parkFromNear = drive.actionBuilder(leftNear)
                .setTangent(Math.toRadians(-60))
                .splineToSplineHeading(parkPose, Math.toRadians(-90), maxVel, maxAccel)
                .build();

        Action parkFromShot = drive.actionBuilder(leftShotBack)
                .setTangent(Math.toRadians(-90))
                .splineToSplineHeading(parkPose, Math.toRadians(-90), maxVel, maxAccel)
                .build();

        Action park = new SequentialAction(
                kit.beginPark(),
                HiveAutoKit.branch(() -> atShot(leftShotBack, leftNear)
                        ? kit.leg(leftShotBack, parkFromShot, parkPose, null)
                        : kit.leg(leftNear, parkFromNear, parkPose, null)));

        Action main = new SequentialAction(
                kit.preloadShot(),
                shotVel(() -> leftNearVel),
                startToFlowerTwo,
                kit.fromFlowerLeg(flowerTwo, flowerTwoToLeftNear, leftNear),
                kit.transfer(),
                HiveAutoKit.branch(() -> {
                    if (!kit.fits(F1_BLOCK_S, leftShotBack)) {
                        kit.log("no time for flower one");
                        return kit.note("skipping flower one");
                    }
                    return new SequentialAction(
                            shotVel(() -> leftShotBackVel),
                            kit.flowerLeg(leftNear, leftNearToFlowerOne, flowerOne, kit.collectFromFlowerPressed(BiobuzzRobotConstants.flowerCollectTime)),
                            kit.fromFlowerLeg(flowerOne, backToShoot, leftShotBack),
                            drive.settleTo(leftShotBack, SHOT_SETTLE_MAX_S),
                            kit.transfer());
                }),
                HiveAutoKit.branch(() -> {
                    boolean fromBack = atShot(leftShotBack, leftNear);
                    double rollers = fromBack ? rollersFromBack : rollersFromNear;
                    if (kit.fits(fromBack ? WALL_SHOOT_FROM_BACK_S : WALL_SHOOT_FROM_NEAR_S, leftNear)) {
                        kit.log("wall set - intake and shoot at leftNear");
                        return new SequentialAction(
                                shotVel(() -> leftNearVel),
                                kit.withWallCollect(fromBack ? wallFromBackToNear : wallFromNearToNear, rollers),
                                kit.transfer(),
                                park);
                    }
                    if (kit.fits(fromBack ? WALL_PARK_FROM_BACK_S : WALL_PARK_FROM_NEAR_S, parkPose)) {
                        kit.log("wall set - intake only, then park");
                        return new SequentialAction(
                                kit.beginPark(),
                                kit.withWallCollect(fromBack ? wallFromBackToPark : wallFromNearToPark, rollers));
                    }
                    kit.log("no time for the wall set");
                    return park;
                }));

        kit.checkPrebuilt("startToFlowerTwo", startToFlowerTwo);
        kit.checkPrebuilt("flowerTwoToLeftNear", flowerTwoToLeftNear);
        kit.checkPrebuilt("leftNearToFlowerOne", leftNearToFlowerOne);
        kit.checkPrebuilt("backToShoot", backToShoot);
        kit.checkPrebuilt("wallFromBackToNear", wallFromBackToNear);
        kit.checkPrebuilt("wallFromBackToPark", wallFromBackToPark);
        kit.checkPrebuilt("wallFromNearToNear", wallFromNearToNear);
        kit.checkPrebuilt("wallFromNearToPark", wallFromNearToPark);
        kit.checkPrebuilt("parkFromNear", parkFromNear);
        kit.checkPrebuilt("parkFromShot", parkFromShot);

        double nectarShootingVel = BiobuzzRobotConstants.nectarFixedShootingVel;
        while (!isStarted() && !isStopRequested()) {
            AllianceSelector.poll(gamepad1, gamepad2);
            AllianceSelector.show(telemetry);
            telemetry.addLine("Paths Built - Ready To Start");
            telemetry.addData("HIVE clearance", kit.clearanceSummary());
            telemetry.update();
        }
        if (isStopRequested()) return;

        kit.start();
        Actions.runBlocking(
                new ParallelAction(
                        bulkRead.update(),
                        intake2_0.updateFlywheelPID(),
                        intake2_0.runShooter(preLoadVel, nectarShootingVel, 30),
                        kit.guardPark(main)
                )
        );
        PoseStorage.storeAutoEndPose(AllianceSelector.red(), drive.pose);
    }

    private Action shotVel(java.util.function.DoubleSupplier vel) {
        return new InstantAction(() -> intake2_0.runFlywheels(vel.getAsDouble()));
    }

    private boolean atShot(Pose2d shot, Pose2d near) {
        return Math.hypot(drive.pose.position.x - shot.position.x, drive.pose.position.y - shot.position.y)
                < Math.hypot(drive.pose.position.x - near.position.x, drive.pose.position.y - near.position.y);
    }

    private TrajectoryActionBuilder toGardenBuilder(Pose2d start, double startTangentDeg,
                                                    VelConstraint maxVel, AccelConstraint maxAccel) {
        return drive.actionBuilder(start)
                .setTangent(Math.toRadians(startTangentDeg))
                .splineToSplineHeading(new Pose2d(-33, -40, Math.toRadians(0)), Math.toRadians(0), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(30, -40), Math.toRadians(0), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(56, -34, Math.toRadians(285)), Math.toRadians(-45), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(63, -41.5), Math.toRadians(-90), maxVel, maxAccel);
    }

    private Action toGarden(Pose2d start, double startTangentDeg, VelConstraint maxVel, AccelConstraint maxAccel) {
        return toGardenBuilder(start, startTangentDeg, maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(63, -48), Math.toRadians(-90), maxVel, maxAccel)
                .build();
    }

    private Action wallLeg(Pose2d start, double startTangentDeg, boolean toNear, Vector2d gardenEnd,
                           Pose2d leftNear, Pose2d parkPose,
                           VelConstraint maxVel, VelConstraint maxIntakeVel, AccelConstraint maxAccel) {
        TrajectoryActionBuilder b = toGardenBuilder(start, startTangentDeg, maxVel, maxAccel)
                .splineToConstantHeading(gardenEnd, Math.toRadians(-90), maxIntakeVel, maxAccel)
                .waitSeconds(WALL_SET_DWELL_S)
                .setTangent(Math.toRadians(135))
                .splineToSplineHeading(new Pose2d(30, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel);
        if (toNear) {
            return b.splineToLinearHeading(new Pose2d(-33, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                    .splineToSplineHeading(leftNear, Math.toRadians(180), maxVel, maxAccel)
                    .build();
        }
        return b.splineToLinearHeading(new Pose2d(-38, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-49.5, -50, Math.toRadians(90)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(parkPose.position, Math.toRadians(-90), maxVel, maxAccel)
                .build();
    }
}
