package org.firstinspires.ftc.teamcode.opmodes;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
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
    public static double START_Y = -33;
    public static double GARDEN_SWING_Y = -52;
    public static double GARDEN_SWING_TANGENT_DEG = 255;
    public static double INTAKE_ANGLE_DEG = 10;
    public static double SHAKE_STRAFE_IN = 2.5;
    public static double SHAKE_IN = 3.0;
    public static int SHAKE_MOVES = 3;
    public static double GARDEN_INTAKE_VEL = 8;
    public static double GARDEN_ROLLERS_Y = -40;
    public static double FLOWER_ONE_SHOOT_S = 2.0;
    public static double GATE_LEAD_MARGIN_S = 0.05;
    public static double GATE_OPEN_MIN_IN = 2.0;
    public static double PRELOAD_GATE_SPEED_FRACTION = 0.9;
    public static double FLOWER_CONTACT_VEL = 18;
    public static double FLOWER_CONTACT_ZONE_IN = 5;
    public static double FLOWER_TWO_APPROACH_IN = 10.0;
    public static double LAG_ALLOWANCE_S = 0.15;
    public static double BUDGET_SLACK_S = 0.1;
    public static double preLoadVel = 780;
    public static double flowerOneStagingVel = 730;
    public static double flowerOneVel = 750;
    public static double flowerTwoShotVel = 745;

    private MecanumDriveEnhanced fast;
    private HiveAutoKit kit;
    private Turret turret;

    @Override
    public void runOpMode() throws InterruptedException {
        Pose2d beginPose = new Pose2d(72 - BiobuzzRobotConstants.robotWidthIn / 2, START_Y, Math.toRadians(270));
        initAuto(beginPose);
        fast = new MecanumDriveEnhanced(drive);
        turret = intake2_0.turret;

        double intakeHeading = 270 + INTAKE_ANGLE_DEG;
        Pose2d gardenEnd = new Pose2d(62, -60.8, Math.toRadians(intakeHeading));
        Vector2d shakeSide = offset(gardenEnd.position, intakeHeading - 90, SHAKE_STRAFE_IN);
        Vector2d shakeBack = offset(shakeSide, intakeHeading + 180, SHAKE_IN);
        Pose2d flowerOne = new Pose2d(-57, -26.1, Math.toRadians(180));
        Pose2d flowerOneStaging = HiveAutoKit.flowerStaging(flowerOne);
        Vector2d flowerOneOut = new Vector2d(-47, -26.1);
        Vector2d flowerOneBack = new Vector2d(-49, -26.1);
        Pose2d flowerTwo = new Pose2d(22, -57, Math.toRadians(-90));
        Pose2d flowerTwoStaging = approach(flowerTwo, -90, FLOWER_TWO_APPROACH_IN);
        Vector2d flowerTwoOut = new Vector2d(22, -49);
        Vector2d shotRunStart = new Vector2d(-2, -37.5);
        Vector2d shotRunEnd = new Vector2d(-29, -37);
        Pose2d flowerTwoShot = new Pose2d(-54, -38, Math.toRadians(9));
        Pose2d parkPose = new Pose2d(-51, -58, Math.toRadians(270));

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
        kit.prepare(flowerTwoShot, parkPose);

        Side[] aim = {Side.RIGHT};

        Action startToGarden = fast.actionBuilder(beginPose, EndMode.NONE)
                .setTangent(Math.toRadians(270))
                .splineToConstantHeading(new Vector2d(beginPose.position.x, GARDEN_SWING_Y), Math.toRadians(270), gardenVel, accel)
                .splineToSplineHeading(gardenEnd, Math.toRadians(GARDEN_SWING_TANGENT_DEG), gardenVel, accel)
                .build();

        int shakeMoves = SHAKE_MOVES | 1;
        TrajectoryActionBuilder shakeBuilder = fast.actionBuilder(gardenEnd, EndMode.NONE).strafeTo(shakeSide);
        for (int i = 0; i < shakeMoves; i++) shakeBuilder = shakeBuilder.strafeTo(i % 2 == 0 ? shakeBack : shakeSide);
        Action shake = shakeBuilder.build();

        Action gardenToStaging = fast.pivotChain(new Pose2d(shakeBack, Math.toRadians(intakeHeading)), EndMode.SOFT)
                .then(fast.actionBuilder(new Pose2d(shakeBack, Math.toRadians(166)), EndMode.NONE)
                        .setTangent(Math.toRadians(166))
                        .splineTo(new Vector2d(13.2, -46.9), Math.toRadians(166), vel, accel)
                        .splineTo(flowerOneStaging.position, Math.toRadians(149), vel, accel)
                        .build())
                .endHeading(Math.toRadians(180))
                .build();

        Action wallSet = new SequentialAction(startToGarden, shake, gardenToStaging);
        double rollersAt = MecanumDriveEnhanced.timeUntil(wallSet, p -> p.position.y <= GARDEN_ROLLERS_Y);
        double rollersRun = Math.max(HiveAutoKit.WALL_COLLECT_MIN_S, MecanumDriveEnhanced.motionTime(wallSet) - rollersAt);
        Action wallSetLeg = new ParallelAction(wallSet,
                fast.whenPose(p -> p.position.y <= GARDEN_ROLLERS_Y, rollersAt + 1.5, intake2_0.collectToGate(rollersRun)));

        Action stagingToFlowerOne = fast.actionBuilder(flowerOneStaging, EndMode.SOFT)
                .setTangent(Math.toRadians(180))
                .splineToConstantHeading(flowerOne.position, Math.toRadians(180), flowerOneVelLimit, accel)
                .build();

        Action flowerOneToFlowerTwo = fast.pivotChain(flowerOne, EndMode.SOFT)
                .then(fast.actionBuilder(flowerOne, EndMode.NONE)
                        .setTangent(Math.toRadians(0))
                        .splineToConstantHeading(flowerOneBack, Math.toRadians(0), vel, accel)
                        .splineToSplineHeading(new Pose2d(-17.5, -40, Math.toRadians(170)), Math.toRadians(0), vel, accel)
                        .splineToSplineHeading(new Pose2d(6, -40, Math.toRadians(196)), Math.toRadians(0), vel, accel)
                        .splineToSplineHeading(flowerTwoStaging, Math.toRadians(-90), vel, accel)
                        .splineToConstantHeading(flowerTwo.position, Math.toRadians(-90), flowerTwoVelLimit, accel)
                        .build())
                .build();

        Action flowerTwoToPark = fast.pivotChain(flowerTwo, EndMode.NONE)
                .then(fast.actionBuilder(flowerTwo, EndMode.NONE)
                        .setReversed(true)
                        .splineTo(flowerTwoOut, Math.toRadians(90), vel, accel)
                        .splineTo(new Vector2d(1, -39), Math.toRadians(180), vel, accel)
                        .splineTo(new Vector2d(-40, -39), Math.toRadians(180), vel, accel)
                        .splineTo(parkPose.position, Math.toRadians(-90), vel, accel)
                        .build())
                .build();

        double shotRunDir = Math.atan2(shotRunEnd.y - shotRunStart.y, shotRunEnd.x - shotRunStart.x);
        Action flowerTwoToShot = fast.pivotChain(flowerTwo, EndMode.SOFT)
                .then(fast.actionBuilder(flowerTwo, EndMode.NONE)
                        .setReversed(true)
                        .splineTo(flowerTwoOut, Math.toRadians(90), vel, accel)
                        .splineTo(shotRunStart, shotRunDir, vel, accel)
                        .splineTo(shotRunEnd, shotRunDir, vel, accel)
                        .splineTo(flowerTwoShot.position, flowerTwoShot.heading.toDouble() + Math.PI, vel, accel)
                        .build())
                .build();

        Pose2d parkSide = new Pose2d(-56.5, -54, Math.toRadians(80));
        Vector2d parkPush = new Vector2d(-49.5, -54);
        Action flowerTwoShotToPark = fast.pivotChain(flowerTwoShot, EndMode.NONE)
                .then(fast.actionBuilder(flowerTwoShot, EndMode.NONE)
                        .setTangent(Math.toRadians(-115))
                        .splineToSplineHeading(parkSide, Math.toRadians(-30), vel, accel)
                        .splineToConstantHeading(parkPush, Math.toRadians(0), vel, accel)
                        .build())
                .build();

        Action flowerOneToPark = fast.pivotChain(flowerOne, EndMode.NONE)
                .then(fast.actionBuilder(flowerOne, EndMode.NONE)
                        .setReversed(true)
                        .splineTo(flowerOneOut, Math.toRadians(0), vel, accel)
                        .build(), null, 2)
                .then(fast.actionBuilder(new Pose2d(flowerOneOut, Math.toRadians(-90)), EndMode.NONE)
                        .setTangent(Math.toRadians(-90))
                        .splineTo(parkPose.position, Math.toRadians(-90), vel, accel)
                        .build())
                .build();

        Action stagingToPark = fast.pivotChain(flowerOneStaging, EndMode.NONE)
                .then(fast.actionBuilder(new Pose2d(flowerOneStaging.position, Math.toRadians(-120)), EndMode.NONE)
                        .setTangent(Math.toRadians(-120))
                        .splineTo(parkPose.position, Math.toRadians(-90), vel, accel)
                        .build())
                .build();

        double volley = volleyS();
        double openVolley = BiobuzzRobotConstants.cycleShootingTime;
        double collect = BiobuzzRobotConstants.flowerCollectTime;
        double flowerOneS = openVolley + legS(stagingToFlowerOne, EndMode.SOFT) + FLOWER_ONE_SHOOT_S;
        double flowerOneParkS = Math.max(legS(flowerOneToPark, EndMode.NONE), kit.estimateRoute(flowerOne, parkPose));
        double flowerTwoIntakeS = legS(flowerOneToFlowerTwo, EndMode.SOFT) + collect;
        double flowerTwoShotS = flowerTwoIntakeS + legS(flowerTwoToShot, EndMode.SOFT) + openVolley;
        double flowerTwoShotParkS = Math.max(legS(flowerTwoShotToPark, EndMode.NONE), kit.estimateRoute(flowerTwoShot, parkPose));
        double flowerTwoParkS = Math.max(legS(flowerTwoToPark, EndMode.NONE), kit.estimateRoute(flowerTwo, parkPose));
        double wallSetS = legS(wallSetLeg, EndMode.SOFT);
        double plannedParkS = volley + wallSetS + flowerOneS + flowerTwoShotS + flowerTwoShotParkS;

        Action wallSetArrive = new ParallelAction(openGateOnArrival(wallSet, flowerOneStaging.position),
                fast.whenPose(p -> p.position.y <= GARDEN_ROLLERS_Y, rollersAt + 1.5, intake2_0.collectToGate(rollersRun)));

        Action main = new SequentialAction(
                HiveAutoKit.waitUntil(() -> intake2_0.pollenSpeedFraction() >= PRELOAD_GATE_SPEED_FRACTION,
                        BiobuzzRobotConstants.preloadSpinUpMaxS),
                intake2_0.preOpenGate(),
                kit.aimedShot(turret, BiobuzzRobotConstants.preloadSpinUpMaxS),
                HiveAutoKit.instant(() -> aim[0] = Side.LEFT),
                shotVel(() -> flowerOneStagingVel),
                wallSetArrive,
                HiveAutoKit.branch(() -> {
                    if (!fits(flowerOneS + flowerOneParkS)) {
                        kit.log("no time for flower one");
                        return new SequentialAction(kit.aimedShot(turret), kit.beginPark(), stagingToPark);
                    }
                    return new SequentialAction(
                            shootIntoFlowerOne(stagingToFlowerOne),
                            HiveAutoKit.branch(() -> {
                                if (fits(flowerTwoShotS + flowerTwoShotParkS)) {
                                    kit.log("flower two - assurance volley at flowerTwoShot");
                                    return new SequentialAction(
                                            shotVel(() -> flowerTwoShotVel),
                                            flowerOneToFlowerTwo,
                                            kit.collectFromFlowerPressed(collect),
                                            kit.leaveFlower(openGateOnArrival(flowerTwoToShot, flowerTwoShot.position)),
                                            kit.aimedShot(turret),
                                            kit.beginPark(),
                                            flowerTwoShotToPark);
                                }
                                if (fits(flowerTwoIntakeS + flowerTwoParkS)) {
                                    kit.log("flower two - intake only, park holding it");
                                    return new SequentialAction(
                                            flowerOneToFlowerTwo,
                                            kit.collectFromFlowerPressed(collect),
                                            kit.parkingStarted(),
                                            kit.leaveFlower(flowerTwoToPark),
                                            kit.beginPark());
                                }
                                kit.log("no time for flower two");
                                return new SequentialAction(kit.parkingStarted(), kit.leaveFlower(flowerOneToPark), kit.beginPark());
                            }));
                }));

        double[] shotTurret = {
                HiveAutoKit.turretAngleFor(beginPose, Side.RIGHT),
                HiveAutoKit.turretAngleFor(flowerOneStaging, Side.LEFT),
                HiveAutoKit.turretAngleFor(flowerOne, Side.LEFT),
                HiveAutoKit.turretAngleFor(flowerTwoShot, Side.LEFT)};
        double maxShotTurret = 0;
        for (double a : shotTurret) maxShotTurret = Math.max(maxShotTurret, Math.abs(a));
        double closestGap = Math.min(Math.min(MecanumDriveEnhanced.hiveGap(wallSetLeg), MecanumDriveEnhanced.hiveGap(stagingToFlowerOne)),
                Math.min(Math.min(Math.min(MecanumDriveEnhanced.hiveGap(flowerOneToFlowerTwo), MecanumDriveEnhanced.hiveGap(flowerTwoToPark)),
                                Math.min(MecanumDriveEnhanced.hiveGap(flowerTwoToShot), MecanumDriveEnhanced.hiveGap(flowerTwoShotToPark))),
                        Math.min(MecanumDriveEnhanced.hiveGap(flowerOneToPark), MecanumDriveEnhanced.hiveGap(stagingToPark))));

        bulkRead.setManual();

        while (!isStarted() && !isStopRequested()) {
            AllianceSelector.poll(gamepad1, gamepad2);
            AllianceSelector.show(telemetry);
            turret.refresh();
            telemetry.addData("Turret", "%.1f deg - must face FORWARD at INIT (zeroed there)", turret.getAngleDeg());
            if (Turret.maxAngleDeg() < 180.0 && maxShotTurret > Turret.maxAngleDeg() - 3.0) {
                telemetry.addLine(String.format("TURRET TRAVEL TOO SMALL: shots need %.0f deg, TURRET_LIMIT_DEG is %.0f", maxShotTurret, Turret.maxAngleDeg()));
            }
            telemetry.addLine("Paths Built - Ready To Start");
            telemetry.addData("Plan voltage", "%.2f V", fast.model().voltage);
            telemetry.addData("HIVE clearance", "%.1f in (closest)", closestGap);
            telemetry.addData("Shot turret angles", "preload %.0f, staging %.0f, flower one %.0f, flower two shot %.0f",
                    shotTurret[0], shotTurret[1], shotTurret[2], shotTurret[3]);
            telemetry.addData("Shot distances", "preload %.1f, staging %.1f, flower one %.1f, flower two shot %.1f in",
                    distance(beginPose, Side.RIGHT), distance(flowerOneStaging, Side.LEFT), distance(flowerOne, Side.LEFT), distance(flowerTwoShot, Side.LEFT));
            telemetry.addData("Planned park", "%.1f s + preload spin-up", plannedParkS);
            telemetry.update();
        }
        if (isStopRequested()) return;

        kit.start();
        Actions.runBlocking(
                new ParallelAction(
                        bulkRead.update(),
                        intake2_0.updateFlywheelPID(),
                        intake2_0.runShooter(preLoadVel, 0, 30),
                        kit.guardPark(main),
                        kit.turretTracker(turret, () -> aim[0])
                )
        );
        PoseStorage.storeAutoEndPose(AllianceSelector.red(), drive.pose);
        turret.stop();
    }

    private Action shootIntoFlowerOne(Action stagingToFlowerOne) {
        boolean[] done = {false};
        return new SequentialAction(
                HiveAutoKit.waitUntil(() -> turret.onTarget() && !turret.wasLastCommandClamped() && intake2_0.pollenReadyToShoot(),
                        HiveAutoKit.AIM_WAIT_MAX_S),
                new ParallelAction(
                        intake2_0.feedUntil(() -> done[0]),
                        new SequentialAction(
                                new SleepAction(BiobuzzRobotConstants.cycleShootingTime),
                                shotVel(() -> flowerOneVel),
                                intake2_0.deployFlowerRamp(),
                                stagingToFlowerOne,
                                kit.pressIntoFlower(FLOWER_ONE_SHOOT_S),
                                HiveAutoKit.instant(() -> done[0] = true))));
    }

    private Action openGateOnArrival(Action leg, Vector2d at) {
        double lead = intake2_0.gateOpenS() + GATE_LEAD_MARGIN_S;
        Pose2d from = MecanumDriveEnhanced.poseAtTime(leg, Math.max(0, MecanumDriveEnhanced.motionTime(leg) - lead));
        double within = Math.max(GATE_OPEN_MIN_IN, from == null ? 0 : Math.hypot(from.position.x - at.x, from.position.y - at.y));
        Action gate = intake2_0.preOpenGate();
        return new Action() {
            private boolean driving = true, opening = false, open = false;

            @Override
            public boolean run(@NonNull TelemetryPacket p) {
                if (driving) driving = leg.run(p);
                if (!opening && (!driving || Math.hypot(drive.pose.position.x - at.x, drive.pose.position.y - at.y) <= within)) opening = true;
                if (opening && !open) open = !gate.run(p);
                return driving || !open;
            }

            @Override
            public void preview(@NonNull Canvas c) {
                leg.preview(c);
            }
        };
    }

    private static double volleyS() {
        boolean reverse = BiobuzzTurretTeleOp.TRANSFER_REVERSE_BEFORE_OPEN;
        return (reverse ? BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS / 1000.0 : 0) + BiobuzzRobotConstants.volleyS();
    }

    private static double legS(Action leg, EndMode end) {
        MecanumDriveEnhanced.Params p = MecanumDriveEnhanced.PARAMS;
        double settle = end == EndMode.PRECISE ? p.preciseMaxS : end == EndMode.SOFT ? p.softMaxS : 0;
        return MecanumDriveEnhanced.motionTime(leg) + LAG_ALLOWANCE_S + settle;
    }

    private static Vector2d offset(Vector2d from, double deg, double distance) {
        return new Vector2d(from.x + distance * Math.cos(Math.toRadians(deg)), from.y + distance * Math.sin(Math.toRadians(deg)));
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
