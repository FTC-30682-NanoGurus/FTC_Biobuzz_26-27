package org.firstinspires.ftc.teamcode.opmodes;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinMax;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.Rotation2dDual;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.AllianceSelector;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveAutoKit;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveWatcher;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveWatcher.Side;
import org.firstinspires.ftc.teamcode.library.NGAutoOpMode;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.PoseStorage;

import java.util.Arrays;

@Config
@Autonomous(preselectTeleOp = BiobuzzTurretTeleOp.OPMODE_NAME)
public class Biobuzz3Tip_AlliancePreLoad_Compatible extends NGAutoOpMode{
    public static double MAX_WAIT_FOR_ALLIANCE_TIP_S = 4.2;
    public static double WALL_SET_DWELL_S = 0.25;

    @Override
    public void runOpMode() throws InterruptedException{

        VelConstraint intakeVel = (robotPose, _path, _disp) -> {
            if (robotPose.position.x.value() > 49.0) {
                return 15;
            } else {
                return 40;
            }
        };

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
        double INTAKE_ZONE_Y = -42;
        double INTAKE_VEL = 15;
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

        Pose2d beginPose = new Pose2d(-65, -11, Math.toRadians(0));
        initAuto(beginPose);

        TrajectoryActionBuilder waitForAlliancePreLoadPath = drive.actionBuilder(beginPose)
                .setTangent(Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-52, -14), Math.toRadians(-75), maxVel, maxAccel);

        TrajectoryActionBuilder turnToFlowerOne = HiveAutoKit.approachFlower(waitForAlliancePreLoadPath.endTrajectory().fresh()
                        .afterTime(0, intake2_0.deployFlowerRamp())
                        .setTangent(Math.toRadians(-32)), new Pose2d(-55, -22, Math.toRadians(-179.5)), maxVel, maxAccel)
                .afterTime(0, intake2_0.collectFromFlower(BiobuzzRobotConstants.flowerCollectTime));

        TrajectoryActionBuilder turnToShoot = HiveAutoKit.departFlower(turnToFlowerOne.endTrajectory().fresh(),
                        new Pose2d(-55, -22, Math.toRadians(-179.5)), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(155), maxVel, maxAccel);

        TrajectoryActionBuilder toFlowerTwo = HiveAutoKit.approachFlower(turnToShoot.endTrajectory().fresh()
                        .setTangent(Math.toRadians(-90))
                        .splineToLinearHeading(new Pose2d(0, -41, Math.toRadians(-15)), Math.toRadians(-15), maxVel, maxAccel)
                        .afterTime(0, intake2_0.deployFlowerRamp()), new Pose2d(24, -55, Math.toRadians(-90)), maxVel, maxAccel)
                .afterTime(0, intake2_0.collectFromFlower(BiobuzzRobotConstants.flowerCollectTime));

        TrajectoryActionBuilder crossToShoot = toFlowerTwo.endTrajectory().fresh()
                .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(61, -14, Math.toRadians(-179.5)), Math.toRadians(15), maxVel, maxAccel);

        Pose2d leftShot = new Pose2d(-52, -14, Math.toRadians(0));
        Pose2d leftShotBack = new Pose2d(-52, -14, Math.toRadians(360));
        Pose2d rightShot = new Pose2d(61, -14, Math.toRadians(-179.5));
        Pose2d soloStart = new Pose2d(61, -14, Math.toRadians(180));
        Pose2d wallSet = new Pose2d(62, -58, Math.toRadians(360));
        Pose2d rightNear = new Pose2d(56.69, -40.01, Math.toRadians(155));
        Pose2d leftNear = new Pose2d(-53.48, -43.82, Math.toRadians(30));
        Pose2d flowerOne = new Pose2d(-55, -22, Math.toRadians(180));
        Pose2d parkPose = new Pose2d(-21, -59.5, Math.toRadians(180));

        HiveWatcher hive = new HiveWatcher(hardwareMap, telemetry, AllianceSelector.red());
        HiveAutoKit kit = new HiveAutoKit(drive, intake2_0, hive, telemetry, maxVel, maxAccel,
                parkPose, leftShot, soloStart);

        telemetry.addLine("Preparing fastest routes...");
        telemetry.update();
        kit.prepareDefaults();
        kit.prepare(rightNear, parkPose);
        kit.prepareFlower(leftNear, flowerOne);
        kit.prepare(leftShotBack, parkPose);

        double SOLO_FLOWER_BLOCK_S = 1.94 + 0.4 + BiobuzzRobotConstants.flowerCollectTime + 1.71 + BiobuzzRobotConstants.volleyS() + 0.3;

        Action shootPreLoad = waitForAlliancePreLoadPath.build();
        Action IntakeFromFlowerOne = turnToFlowerOne.build();
        Action shootFlowerOnePollen = kit.leaveFlower(turnToShoot.build());
        Action IntakeFromFlowerTwo = toFlowerTwo.build();
        Action shootFlowerTwoPollen = kit.leaveFlower(crossToShoot.build());

        Action IntakeWallSetandShoot = kit.withWallCollect(new SequentialAction(
                drive.actionBuilder(rightShot)
                        .setTangent(Math.toRadians(-155))
                        .splineToSplineHeading(wallSet, Math.toRadians(25), maxIntakeVel, maxAccel)
                        .waitSeconds(WALL_SET_DWELL_S)
                        .build(),
                drive.actionBuilder(wallSet)
                        .setTangent(Math.atan2(10, -4))
                        .splineToSplineHeading(new Pose2d(58, -48, Math.toRadians(30)), Math.toRadians(105.57), maxVel, maxAccel)
                        .splineToSplineHeading(rightNear, Math.atan2(rightNear.position.y + 48, rightNear.position.x - 58), maxVel, maxAccel)
                        .build()));

        Action park = kit.route(rightNear, parkPose);

        Action soloShootPreLoad = drive.actionBuilder(soloStart)
                .waitSeconds(2)
                .build();

        Action soloIntakeWallSetandShoot = kit.withWallCollect(drive.actionBuilder(soloStart)
                .setTangent(Math.toRadians(-155))
                .splineToSplineHeading(wallSet, Math.toRadians(25), maxIntakeVel, maxAccel)
                .waitSeconds(WALL_SET_DWELL_S)
                .setReversed(true)
                .splineToLinearHeading(new Pose2d(20, -48, Math.toRadians(360)), Math.toRadians(-180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-33, -44, Math.toRadians(360)), Math.toRadians(170), maxVel, maxAccel)
                .splineToSplineHeading(leftNear, Math.toRadians(180), maxVel, maxAccel)
                .build());

        Action soloIntakeFromFlowerOne = new SequentialAction(
                new ParallelAction(intake2_0.deployFlowerRamp(), kit.flowerRoute(leftNear, flowerOne)),
                new SleepAction(0.4),
                intake2_0.collectFromFlower(BiobuzzRobotConstants.flowerCollectTime));

        Action soloShootFlowerOnePollen = kit.departFlower(drive.actionBuilder(flowerOne), flowerOne)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(155), maxVel, maxAccel)
                .build();

        Action soloPark = kit.route(leftShotBack, parkPose);

        telemetry.addLine("Paths Built");
        telemetry.update();

        Action regularPath = new SequentialAction(
                new SequentialAction(
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime)
                ),
                new SequentialAction(
                        IntakeFromFlowerOne,
                        shootFlowerOnePollen,
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime)
                ),
                new SequentialAction(
                        IntakeFromFlowerTwo,
                        shootFlowerTwoPollen,
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime)
                ),
                new SequentialAction(
                        IntakeWallSetandShoot,
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime)
                ),
                new SequentialAction(
                        kit.beginPark(),
                        kit.leg(rightNear, park, parkPose, null)
                )
        );

        Action allianceDidNotTip = new SequentialAction(
                HiveAutoKit.branch(() -> kit.route(drive.pose, soloStart)),
                new ParallelAction(
                        soloShootPreLoad,
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime)
                ),
                new SequentialAction(
                        soloIntakeWallSetandShoot,
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime)
                ),
                HiveAutoKit.branch(() -> {
                    if (kit.fits(SOLO_FLOWER_BLOCK_S, leftShotBack)) {
                        return new SequentialAction(
                                kit.flowerLeg(leftNear, soloIntakeFromFlowerOne, flowerOne, intake2_0.collectFromFlower(BiobuzzRobotConstants.flowerCollectTime)),
                                kit.leaveFlower(soloShootFlowerOnePollen),
                                intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime),
                                kit.beginPark(),
                                kit.leg(leftShotBack, soloPark, parkPose, null)
                        );
                    }
                    kit.log("no time for flower one");
                    return new SequentialAction(
                            kit.beginPark(),
                            HiveAutoKit.branch(() -> kit.route(drive.pose, parkPose))
                    );
                })
        );

        Action main = new SequentialAction(
                shootPreLoad,
                kit.waitForAllianceTip(MAX_WAIT_FOR_ALLIANCE_TIP_S),
                HiveAutoKit.branch(() -> {
                    HiveAutoKit.TipResult tip = kit.allianceTipResult();
                    if (tip == HiveAutoKit.TipResult.NOT_TIPPED) {
                        kit.log("alliance did not tip - going RIGHT to run the 2 tip auto");
                        return allianceDidNotTip;
                    }
                    kit.log(tip == HiveAutoKit.TipResult.TIPPED ? "alliance tipped - shooting" : "no camera frames - shooting as planned");
                    return regularPath;
                })
        );

        double pollenShootingVel = BiobuzzRobotConstants.pollenFixedShootingVel;
        double nectarShootingVel = BiobuzzRobotConstants.nectarFixedShootingVel;

        kit.checkPrebuilt("shootPreLoad", shootPreLoad);
        kit.checkPrebuilt("IntakeFromFlowerOne", IntakeFromFlowerOne);
        kit.checkPrebuilt("shootFlowerOnePollen", shootFlowerOnePollen);
        kit.checkPrebuilt("IntakeFromFlowerTwo", IntakeFromFlowerTwo);
        kit.checkPrebuilt("shootFlowerTwoPollen", shootFlowerTwoPollen);
        kit.checkPrebuilt("IntakeWallSetandShoot", IntakeWallSetandShoot);
        kit.checkPrebuilt("park", park);
        kit.checkPrebuilt("soloIntakeWallSetandShoot", soloIntakeWallSetandShoot);
        kit.checkPrebuilt("soloIntakeFromFlowerOne", soloIntakeFromFlowerOne);
        kit.checkPrebuilt("soloShootFlowerOnePollen", soloShootFlowerOnePollen);
        kit.checkPrebuilt("soloPark", soloPark);

        while (!isStarted() && !isStopRequested()) {
            if (AllianceSelector.poll(gamepad1, gamepad2)) hive.setAlliance(AllianceSelector.red());
            hive.update(drive.pose);
            AllianceSelector.show(telemetry);
            telemetry.addData("Alliance check", hive.ownTagsSeen(2.0) ? "OK - our HIVE tags in view"
                    : hive.otherAllianceTagsSeen(2.0) ? "CHECK ALLIANCE - only the other alliance's tags seen" : "our HIVE tags not seen yet");
            telemetry.addLine("Paths Built - Ready To Start");
            telemetry.addData("HIVE", hive.describe());
            telemetry.addData("HIVE clearance", kit.clearanceSummary());
            telemetry.update();
        }
        if (isStopRequested()) {
            hive.close();
            return;
        }

        kit.start();
        Actions.runBlocking(
                new ParallelAction(
                        bulkRead.update(),
                        intake2_0.updateFlywheelPID(),
                        kit.background(),
                        intake2_0.runShooter(pollenShootingVel, nectarShootingVel, 30),
                        kit.guardPark(main)
                )
        );
        PoseStorage.storeAutoEndPose(AllianceSelector.red(), drive.pose);
        hive.close();
    }
}
