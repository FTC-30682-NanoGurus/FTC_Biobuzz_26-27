package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.AllianceSelector;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveAutoKit;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.HiveWatcher.Side;
import org.firstinspires.ftc.teamcode.Biobuzz_subsystems.Turret;
import org.firstinspires.ftc.teamcode.library.NGAutoOpMode;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDriveEnhanced;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDriveEnhanced.EndMode;
import org.firstinspires.ftc.teamcode.roadrunner.PoseStorage;

import java.util.Arrays;
import java.util.function.DoubleSupplier;

@Config
@Autonomous(preselectTeleOp = BiobuzzTurretTeleOp.OPMODE_NAME)
public class Biobuzz_2_Tip_Enhanced_Auto extends NGAutoOpMode {
    public static double WALL_SET_DWELL_S = 0.40;
    public static double GARDEN_INTAKE_VEL = 8;
    public static double GARDEN_ROLLERS_Y = -40;
    public static double FLOWER_RAMP_LEAD_S = 0.0;
    public static double FLOWER_CONTACT_VEL = 18;
    public static double FLOWER_CONTACT_ZONE_IN = 5;
    public static double FLOWER_TWO_APPROACH_IN = 10.0;
    public static double CONVERGE_ALLOWANCE_S = 0.3;
    public static double BUDGET_SLACK_S = 0.1;
    public static double preLoadVel = 770;
    public static double flowerOneStagingVel = 730;
    public static double flowerOneVel = 750;
    public static double flowerTwoVel = 760;

    private MecanumDriveEnhanced fast;
    private HiveAutoKit kit;
    private Turret turret;

    @Override
    public void runOpMode() throws InterruptedException {
        Pose2d beginPose = new Pose2d(63.0, -14, Math.toRadians(280));
        initAuto(beginPose);
        fast = new MecanumDriveEnhanced(drive);
        turret = intake2_0.turret;

        Pose2d gardenEnd = new Pose2d(63, -65, Math.toRadians(285));
        Pose2d flowerOne = new Pose2d(-57, -26.1, Math.toRadians(180));
        Pose2d flowerOneStaging = HiveAutoKit.flowerStaging(flowerOne);
        Pose2d flowerTwo = new Pose2d(22, -60, Math.toRadians(-90));
        Pose2d flowerTwoStaging = approach(flowerTwo, -90, FLOWER_TWO_APPROACH_IN);
        Pose2d parkPose = new Pose2d(-51, -58, Math.toRadians(0));
        Pose2d parkPoseBack = new Pose2d(-51, -58, Math.toRadians(180));

        VelConstraint vel = fast.vel();
        AccelConstraint accel = fast.accel();
        VelConstraint gardenVel = fast.slowZone(p -> p.position.x > 50 && p.position.y < -48, GARDEN_INTAKE_VEL);
        VelConstraint flowerOneVelLimit = fast.slowZone(p -> near(p, flowerOne, FLOWER_CONTACT_ZONE_IN), FLOWER_CONTACT_VEL);
        VelConstraint flowerTwoVelLimit = fast.slowZone(p -> near(p, flowerTwo, FLOWER_CONTACT_ZONE_IN), FLOWER_CONTACT_VEL);

        VelConstraint kitVel = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(64), new AngularVelConstraint(Math.PI)));
        AccelConstraint kitAccel = new ProfileAccelConstraint(-100, 100);
        kit = new HiveAutoKit(drive, intake2_0, null, telemetry, kitVel, kitAccel, parkPose, flowerOneStaging, beginPose);

        telemetry.addLine("Preparing park estimates...");
        telemetry.update();
        kit.prepare(flowerOneStaging, parkPose);
        kit.prepare(flowerOne, parkPose);
        kit.prepare(flowerTwo, parkPose);

        Side[] aim = {Side.RIGHT};

        Action startToGarden = fast.actionBuilder(beginPose, EndMode.NONE)
                .setTangent(Math.toRadians(-108))
                .splineToSplineHeading(gardenEnd, Math.toRadians(-79), gardenVel, accel)
                .build();

        Action gardenToStaging = fast.actionBuilder(gardenEnd)
                .setTangent(Math.toRadians(115.4))
                .splineToSplineHeading(new Pose2d(30.1, -49.3, Math.toRadians(180)), Math.toRadians(165.2), vel, accel)
                .splineToConstantHeading(new Vector2d(-20.4, -40.1), Math.toRadians(165.0), vel, accel)
                .splineToConstantHeading(flowerOneStaging.position, Math.toRadians(138.8), vel, accel)
                .build();

        Action wallSet = new SequentialAction(startToGarden, new SleepAction(WALL_SET_DWELL_S), gardenToStaging);
        double rollersAt = MecanumDriveEnhanced.timeUntil(wallSet, p -> p.position.y <= GARDEN_ROLLERS_Y);
        double rollersRun = Math.max(HiveAutoKit.WALL_COLLECT_MIN_S, MecanumDriveEnhanced.motionTime(wallSet) - rollersAt);
        Action wallSetLeg = new ParallelAction(wallSet,
                fast.whenPose(p -> p.position.y <= GARDEN_ROLLERS_Y, rollersAt + 1.5, intake2_0.collectToGate(rollersRun)));

        Action stagingToFlowerOne = fast.actionBuilder(flowerOneStaging, EndMode.SOFT)
                .setTangent(Math.toRadians(180))
                .splineToConstantHeading(flowerOne.position, Math.toRadians(180), flowerOneVelLimit, accel)
                .build();

        Action flowerOneToFlowerTwo = fast.actionBuilder(flowerOne, EndMode.SOFT)
                .setTangent(Math.toRadians(0))
                .splineToConstantHeading(HiveAutoKit.flowerDepart(flowerOne), Math.toRadians(-36.2), vel, accel)
                .splineToSplineHeading(new Pose2d(-0.5, -39.0, Math.toRadians(195.4)), Math.toRadians(-5.5), vel, accel)
                .splineToSplineHeading(flowerTwoStaging, Math.toRadians(-90), vel, accel)
                .splineToConstantHeading(flowerTwo.position, Math.toRadians(-90), flowerTwoVelLimit, accel)
                .build();

        Action flowerTwoToPark = fast.actionBuilder(flowerTwo, EndMode.SOFT)
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(HiveAutoKit.flowerDepart(flowerTwo), Math.toRadians(106.1), vel, accel)
                .splineToSplineHeading(new Pose2d(0.3, -37.9, Math.toRadians(-5.3)), Math.toRadians(175.9), vel, accel)
                .splineToSplineHeading(approach(parkPose, -90, 4), Math.toRadians(-90), vel, accel)
                .splineToConstantHeading(parkPose.position, Math.toRadians(-90), vel, accel)
                .build();

        Action flowerOneToPark = fast.actionBuilder(flowerOne, EndMode.SOFT)
                .setTangent(Math.toRadians(0))
                .splineToConstantHeading(HiveAutoKit.flowerDepart(flowerOne), Math.toRadians(-33.3), vel, accel)
                .splineToSplineHeading(new Pose2d(-48.0, -32.1, Math.toRadians(180)), Math.toRadians(-103.0), vel, accel)
                .splineToSplineHeading(approach(parkPoseBack, -90, 4), Math.toRadians(-90), vel, accel)
                .splineToConstantHeading(parkPoseBack.position, Math.toRadians(-90), vel, accel)
                .build();

        Action stagingToPark = fast.actionBuilder(flowerOneStaging, EndMode.SOFT)
                .setTangent(Math.toRadians(-123.3))
                .splineToSplineHeading(new Pose2d(-47.4, -36.5, Math.toRadians(180)), Math.toRadians(-109.0), vel, accel)
                .splineToSplineHeading(approach(parkPoseBack, -90, 4), Math.toRadians(-90), vel, accel)
                .splineToConstantHeading(parkPoseBack.position, Math.toRadians(-90), vel, accel)
                .build();

        double volley = BiobuzzRobotConstants.volleyS();
        double collect = BiobuzzRobotConstants.flowerCollectTime;
        double converge = CONVERGE_ALLOWANCE_S;
        double flowerOneS = FLOWER_RAMP_LEAD_S + MecanumDriveEnhanced.motionTime(stagingToFlowerOne) + converge + collect + volley;
        double flowerOneParkS = Math.max(MecanumDriveEnhanced.motionTime(flowerOneToPark) + converge, kit.estimateRoute(flowerOne, parkPose));
        double flowerTwoIntakeS = MecanumDriveEnhanced.motionTime(flowerOneToFlowerTwo) + converge + collect;
        double flowerTwoShotS = flowerTwoIntakeS + volley;
        double flowerTwoParkS = Math.max(MecanumDriveEnhanced.motionTime(flowerTwoToPark) + converge, kit.estimateRoute(flowerTwo, parkPose));
        double wallSetS = MecanumDriveEnhanced.motionTime(wallSetLeg) + converge + volley;
        double plannedParkS = volley + wallSetS + flowerOneS + flowerTwoShotS + flowerTwoParkS;

        Action main = new SequentialAction(
                kit.aimedShot(turret, BiobuzzRobotConstants.preloadSpinUpMaxS),
                HiveAutoKit.instant(() -> aim[0] = Side.LEFT),
                shotVel(() -> flowerOneStagingVel),
                wallSetLeg,
                kit.aimedShot(turret),
                HiveAutoKit.branch(() -> {
                    if (!fits(flowerOneS + flowerOneParkS)) {
                        kit.log("no time for flower one");
                        return new SequentialAction(kit.beginPark(), stagingToPark);
                    }
                    return new SequentialAction(
                            shotVel(() -> flowerOneVel),
                            new SleepAction(FLOWER_RAMP_LEAD_S),
                            new ParallelAction(intake2_0.deployFlowerRamp(), stagingToFlowerOne),
                            kit.collectFromFlowerPressed(collect),
                            flowerShot(),
                            HiveAutoKit.branch(() -> {
                                if (fits(flowerTwoShotS + flowerTwoParkS)) {
                                    kit.log("flower two - assurance volley at the flower");
                                    return new SequentialAction(
                                            shotVel(() -> flowerTwoVel),
                                            flowerOneToFlowerTwo,
                                            kit.collectFromFlowerPressed(collect),
                                            flowerShot(),
                                            kit.leaveFlower(flowerTwoToPark),
                                            kit.beginPark());
                                }
                                if (fits(flowerTwoIntakeS + flowerTwoParkS)) {
                                    kit.log("flower two - intake only, park holding it");
                                    return new SequentialAction(
                                            flowerOneToFlowerTwo,
                                            kit.collectFromFlowerPressed(collect),
                                            kit.leaveFlower(flowerTwoToPark),
                                            kit.beginPark());
                                }
                                kit.log("no time for flower two");
                                return new SequentialAction(kit.leaveFlower(flowerOneToPark), kit.beginPark());
                            }));
                }));

        double[] shotTurret = {
                HiveAutoKit.turretAngleFor(beginPose, Side.RIGHT),
                HiveAutoKit.turretAngleFor(flowerOneStaging, Side.LEFT),
                HiveAutoKit.turretAngleFor(flowerOne, Side.LEFT),
                HiveAutoKit.turretAngleFor(flowerTwo, Side.LEFT)};
        double maxShotTurret = 0;
        for (double a : shotTurret) maxShotTurret = Math.max(maxShotTurret, Math.abs(a));
        double closestGap = Math.min(Math.min(MecanumDriveEnhanced.hiveGap(wallSetLeg), MecanumDriveEnhanced.hiveGap(stagingToFlowerOne)),
                Math.min(Math.min(MecanumDriveEnhanced.hiveGap(flowerOneToFlowerTwo), MecanumDriveEnhanced.hiveGap(flowerTwoToPark)),
                        Math.min(MecanumDriveEnhanced.hiveGap(flowerOneToPark), MecanumDriveEnhanced.hiveGap(stagingToPark))));

        bulkRead.setManual();

        double nectarShootingVel = BiobuzzRobotConstants.nectarFixedShootingVel;
        while (!isStarted() && !isStopRequested()) {
            AllianceSelector.poll(gamepad1, gamepad2);
            AllianceSelector.show(telemetry);
            turret.refresh();
            telemetry.addData("Turret", "%.1f deg - must face FORWARD at INIT (zeroed there)", turret.getAngleDeg());
            if (maxShotTurret > Turret.maxAngleDeg() - 3.0) {
                telemetry.addLine(String.format("TURRET TRAVEL TOO SMALL: shots need %.0f deg, TURRET_LIMIT_DEG is %.0f", maxShotTurret, Turret.maxAngleDeg()));
            }
            telemetry.addLine("Paths Built - Ready To Start");
            telemetry.addData("Plan voltage", "%.2f V", fast.model().voltage);
            telemetry.addData("HIVE clearance", "%.1f in (closest)", closestGap);
            telemetry.addData("Shot turret angles", "preload %.0f, staging %.0f, flower one %.0f, flower two %.0f",
                    shotTurret[0], shotTurret[1], shotTurret[2], shotTurret[3]);
            telemetry.addData("Shot distances", "preload %.1f, staging %.1f, flower one %.1f, flower two %.1f in",
                    distance(beginPose, Side.RIGHT), distance(flowerOneStaging, Side.LEFT), distance(flowerOne, Side.LEFT), distance(flowerTwo, Side.LEFT));
            telemetry.addData("Planned park", "%.1f s + preload spin-up", plannedParkS);
            telemetry.update();
        }
        if (isStopRequested()) return;

        kit.start();
        Actions.runBlocking(
                new ParallelAction(
                        bulkRead.update(),
                        intake2_0.updateFlywheelPID(),
                        intake2_0.runShooter(preLoadVel, nectarShootingVel, 30),
                        kit.guardPark(main),
                        kit.turretTracker(turret, () -> aim[0])
                )
        );
        PoseStorage.storeAutoEndPose(AllianceSelector.red(), drive.pose);
        turret.stop();
    }

    private Action flowerShot() {
        return new SequentialAction(
                HiveAutoKit.instant(intake2_0::endFlowerIntakeKeepRamp),
                HiveAutoKit.waitUntil(() -> turret.onTarget() && !turret.wasLastCommandClamped() && intake2_0.pollenReadyToShoot(),
                        HiveAutoKit.AIM_WAIT_MAX_S),
                new ParallelAction(
                        intake2_0.feedPollen(BiobuzzRobotConstants.cycleShootingTime),
                        kit.pressIntoFlower(BiobuzzRobotConstants.volleyS())));
    }

    private boolean fits(double seconds) {
        return kit.remaining() >= seconds + HiveAutoKit.PARK_MARGIN_S + BUDGET_SLACK_S;
    }

    private Action shotVel(DoubleSupplier vel) {
        return new InstantAction(() -> intake2_0.runFlywheels(vel.getAsDouble()));
    }

    private static double distance(Pose2d pose, Side side) {
        Vector2d o = HiveAutoKit.opening(side);
        return Turret.exitDistanceIn(pose, o.x, o.y);
    }

    private static Pose2d approach(Pose2d end, double tangentDeg, double distance) {
        double t = Math.toRadians(tangentDeg);
        return new Pose2d(end.position.x - distance * Math.cos(t), end.position.y - distance * Math.sin(t), end.heading.toDouble());
    }

    private static boolean near(Pose2d p, Pose2d target, double distance) {
        return Math.hypot(p.position.x - target.position.x, p.position.y - target.position.y) < distance;
    }
}
