package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Action;
import com.noahbres.meepmeep.roadrunner.entity.TurnActionStub;
import com.noahbres.meepmeep.roadrunner.entity.TrajectoryActionStub;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.Arclength;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinMax;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PosePath;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.Rotation2dDual;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.ColorScheme;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import org.jetbrains.annotations.NotNull;

import java.awt.Color;
import java.awt.Image;
import java.io.File;
import java.io.IOException;
import java.util.Arrays;

import javax.imageio.ImageIO;

public class MeepMeepTestingNikhil {
    // Head-on FLOWER approach, as in the autos: BiobuzzRobotConstants.flowerApproachIn and
    // HiveAutoKit.flowerStaging / approachFlower. Keep in sync with those.
    static final double FLOWER_APPROACH_IN = 15.0;
    // BiobuzzRobotConstants.cycleShootingTime: every volley (4 pollen) in every auto.
    static final double CYCLE_SHOOTING_TIME = 1.0;
    // BiobuzzRobotConstants.flowerCollectTime: every collectFromFlower in every BIOBUZZ auto.
    static final double FLOWER_COLLECT_TIME = 2.5;
    // BiobuzzRobotConstants.gateTravelS(closed 0.88 -> open 0.62): the transfer waits for the gate to swing open.
    static final double GATE_OPEN_S = Math.abs(0.62 - 0.88) * 180.0 / 60.0 * 0.25 + 0.0;
    // BiobuzzTurretTeleOp.TRANSFER_PRE_OPEN_REVERSE_MS: the transfer reverses before the gate opens, every volley.
    static final double PRE_OPEN_REVERSE_S = 0.15;
    // One volley as the autos run it: gate swing, then one cycle.
    static final double VOLLEY_S = PRE_OPEN_REVERSE_S + GATE_OPEN_S + CYCLE_SHOOTING_TIME;
    // BiobuzzRobotConstants.preloadSpinUpMaxS: the preload waits up to this for the flywheel (worst case shown).
    static final double PRELOAD_SPINUP_S = 4.0;
    // Which autos to draw. PRELOAD = purple, 2 TIP AUTO (Biobuzz_2_Tip_Auto, no camera) = cyan.
    static final boolean SHOW_PRELOAD_AUTO = false;
    static final boolean SHOW_PARK_AUTO = false;
    static final boolean SHOW_LEFT_PRELOAD_AUTO = false;
    static final boolean SHOW_2TIP_AUTO = false;
    static final boolean SHOW_HIVE_AUTOS = false;
    // Biobuzz_2_Tip_HiveAuto, both branches at once: orange = preload TIPPED, blue = preload did NOT tip.
    static final boolean SHOW_2TIP_HIVE_BRANCHES = false;
    // Biobuzz_2_Tip_TurretAuto, both branches: magenta = preload TIPPED, green = preload did NOT tip. The turret
    // aims at the CELL the whole time, so the robot's heading is whatever drives fastest.
    static final boolean SHOW_TURRET_2TIP = false;
    // Biobuzz_2_Tip_FlowerFirst_Auto (pink): preload, bottom FLOWER (24,-55) shot at leftNear, FLOWER 1 shot at
    // (-52,-14), then the wall set only if the kit's time check allows it, then park in the zone's LEFT corner.
    static final boolean SHOW_FLOWER_FIRST = false;
    // Which wall-set choice to draw (the robot picks it at run time from the time left):
    //   0 = no time: park straight from (-52,-14)  (what the offline timing predicts, parked ~22-23 s)
    //   1 = intake the wall set, then park (garden -> above the zone's right side -> left corner)
    //   2 = intake the wall set, shoot it at leftNear, then park
    static final int FLOWER_FIRST_WALL_SET = 0;
    // Biobuzz_2_Tip_HiveAuto.TIP_START_WAIT_S: no tip start seen in this long after the preload = not tipped.
    static final double TIP_START_WAIT_S = 3.5;
    // How long after the preload volley the tip start is seen in the TIPPED branch (the wait ends right then).
    static final double TIP_SEEN_AFTER_PRELOAD_S = 0.0;
    // Leaving a FLOWER: straight back this far with the ramp still down, then the ramp goes up
    // (BiobuzzRobotConstants.flowerRampClearIn, HiveAutoKit.departFlower / leaveFlower).
    static final double FLOWER_RAMP_CLEAR_IN = 8.0;

    // Biobuzz_2_Tip_Enhanced_Auto (gold), 360 TURRET robot driven by MecanumDriveEnhanced. Every pivot is part
    // of a PIVOT CHAIN (PivotChainPath copy below): the pivot and the drive after it are ONE motion timed by the
    // motor-model profile, so the robot never stops between turning and driving (a full-speed pivot rolls
    // tank-style into the first few inches of the next straight, no wheel speed step). Start on the right wall facing down at the wall set (64.5,-33,270), turret
    // turned back at the RIGHT CELL (-109 deg), preload, forward into the GARDEN nose 10 deg toward the wall,
    // strafe 2.5 in right + short back/forth shake ending backed off the wall, pivot+straight under the HIVE to
    // FLOWER 1's line-up pose (pivot to 180 on arrival), wall-set shot, straight into FLOWER 1, shot from it,
    // back straight out then curve a little down, one snap pivot, straight backward to above the bottom FLOWER,
    // snap pivot down + straight into it (front 0.8 in off its face),
    // assurance shot, back out and one continuous backward arc (no stop), a little wide around the parked
    // partner, into the park (ends facing up, heading 90).
    static final boolean SHOW_ENHANCED_2TIP = true;
    // Which bottom-FLOWER choice to draw (the robot picks it at run time from the time left):
    //   0 = no time: park from FLOWER 1
    //   1 = intake the bottom FLOWER, then park holding it for TeleOp
    //   2 = intake the bottom FLOWER, back out past the HIVE, stop at (-54,-38) for the assurance
    //       volley at the rear (LEFT) CELL (~45 in), then curve down the left of the LOADING ZONE and
    //       strafe right into it, pushing a partner parked there
    // The longer shot + strafe-push park legs are paid for by the continuous FLOWER 1 -> FLOWER 2 route (~0.3 s each way).
    static final int ENHANCED_F2 = 2;
    // Biobuzz_2_Tip_Enhanced_Auto: START_Y, INTAKE_ANGLE_DEG, SHAKE_STRAFE_IN, SHAKE_IN, SHAKE_MOVES.
    static final double ENHANCED_START_Y = -33;   // back edge on the tile seam 24 in below center, side on the wall
    static final double ENHANCED_INTAKE_ANGLE_DEG = 10;
    static final double ENHANCED_SHAKE_STRAFE_IN = 2.5;
    static final double ENHANCED_SHAKE_IN = 3.0;
    static final int ENHANCED_SHAKE_MOVES = 3;
    // MecanumDriveEnhanced.PARAMS.pivotBlendDeg / pivotBlendIn.
    static final double ENHANCED_PIVOT_BLEND_DEG = 20;
    static final double ENHANCED_PIVOT_BLEND_IN = 4;
    static final double ENHANCED_GARDEN_VEL = 8;
    // Typical end convergence of MecanumDriveEnhanced at a shot pose (PRECISE leaves as soon as it settles).
    static final double ENHANCED_CONVERGE_S = 0.15;
    // Biobuzz_2_Tip_Enhanced_Auto.FLOWER_ONE_SHOOT_S: shooting + intaking at FLOWER 1 with the gate open.
    static final double ENHANCED_FLOWER_ONE_SHOOT_S = 2.0;
    // Battery voltage the enhanced profile plans with (MecanumDriveEnhanced.planVoltage of a ~12.7 V battery).
    static final double ENHANCED_PLAN_VOLTAGE = 12.0;
    // MecanumDriveEnhanced.PARAMS.maxAngAccel (pivot angular acceleration, rad/s^2).
    static final double ENHANCED_MAX_ANG_ACCEL = 12.0;

    // true: the old paths (before the head-on FLOWER approach) run too, so the two can be compared.
    //   2 TIP: old = white bot, new = orange bot.   3 TIP: old = green bot, new = red bot.
    static final boolean SHOW_OLD_PATHS = false;

    /**
     * The enhanced drive's motor model, as MecanumDriveEnhanced.rebuildModel builds it from MecanumDrive.PARAMS
     * and MecanumDriveEnhanced.PARAMS. Keep in sync with those.
     */
    static EnhancedProfile.Model enhancedModel() {
        double inPerTick = 0.00302457466918715, lateralInPerTick = 0.0022070891447778527, trackWidthTicks = 3844.150645250381;
        EnhancedProfile.Model m = new EnhancedProfile.Model();
        m.trackWidthIn = inPerTick * trackWidthTicks;
        m.lateralMultiplier = inPerTick / lateralInPerTick;
        m.kS = 0.968713083936775;
        m.kV = 0.0004425249415471155 / inPerTick;
        m.kA = 0.0001 / inPerTick;
        m.voltage = ENHANCED_PLAN_VOLTAGE;
        m.driveVoltageFraction = 0.93;
        m.brakeCurrentFraction = 1.0;
        m.maxWheelVel = 72;
        m.maxWheelAccel = 140;
        m.maxWheelDecel = 160;
        m.maxPathAccel = 130;
        m.maxPathDecel = 140;
        m.maxCentripetalAccel = 160;
        m.maxAngVel = 4.5;
        m.resolution = 0.25;
        return m;
    }

    static final EnhancedProfile.Model ENHANCED_MODEL = enhancedModel();
    static final MecanumKinematics ENHANCED_KINEMATICS =
            new MecanumKinematics(ENHANCED_MODEL.trackWidthIn, ENHANCED_MODEL.lateralMultiplier);

    /** MecanumDriveEnhanced.vel(): wheel cruise speed the motor model allows, and the angular speed cap. */
    static VelConstraint enhancedVel() {
        return new MinVelConstraint(Arrays.asList(
                ENHANCED_KINEMATICS.new WheelVelConstraint(ENHANCED_MODEL.cruiseWheelVel()),
                new AngularVelConstraint(ENHANCED_MODEL.maxAngVel)));
    }

    /** MecanumDriveEnhanced.slowZone(): enhancedVel(), capped at inPerS while the robot is inside the zone. */
    static VelConstraint enhancedSlowZone(java.util.function.Predicate<Pose2d> zone, double inPerS) {
        VelConstraint v = enhancedVel();
        return (robotPose, path, disp) -> {
            double fast = v.maxRobotVel(robotPose, path, disp);
            return zone.test(robotPose.value()) ? Math.min(fast, inPerS) : fast;
        };
    }

    /**
     * MecanumDriveEnhanced.actionBuilder(): every trajectory is re-timed by the motor model, and MeepMeep plays
     * the re-timed one.
     */
    static TrajectoryActionBuilder enhancedBuilder(Pose2d beginPose) {
        return new TrajectoryActionBuilder(
                TurnActionStub::new,
                traj -> new TrajectoryActionStub(EnhancedProfile.retime(traj, ENHANCED_MODEL)),
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                beginPose, 0.0,
                new TurnConstraints(ENHANCED_MODEL.maxAngVel, -ENHANCED_MAX_ANG_ACCEL, ENHANCED_MAX_ANG_ACCEL),
                enhancedVel(), new ProfileAccelConstraint(-1000, 1000));
    }

    /** The single path a TrajectoryActionBuilder leg builds (for a pivot chain). */
    static PosePath enhancedPath(Pose2d begin, java.util.function.UnaryOperator<TrajectoryActionBuilder> leg) {
        PosePath[] out = new PosePath[1];
        TrajectoryActionBuilder b = new TrajectoryActionBuilder(
                TurnActionStub::new,
                traj -> { out[0] = traj.path; return new TrajectoryActionStub(traj); },
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                begin, 0.0,
                new TurnConstraints(ENHANCED_MODEL.maxAngVel, -ENHANCED_MAX_ANG_ACCEL, ENHANCED_MAX_ANG_ACCEL),
                enhancedVel(), new ProfileAccelConstraint(-1000, 1000));
        leg.apply(b).build();
        return out[0];
    }

    /** MecanumDriveEnhanced.pivotChain(): a chain builder with the drive's blend settings. */
    static PivotChainPath.Builder enhancedChain(Pose2d start) {
        return new PivotChainPath.Builder(start, ENHANCED_MODEL.trackWidthIn,
                Math.toRadians(ENHANCED_PIVOT_BLEND_DEG), ENHANCED_PIVOT_BLEND_IN);
    }

    /** A pivot chain played in MeepMeep with its real (one-motion) timing. */
    static Action enhancedChainAction(PivotChainPath chain) {
        return new TrajectoryActionStub(EnhancedProfile.retimeChain(chain, ENHANCED_MODEL));
    }

    /** Biobuzz_2_Tip_Enhanced_Auto.approach(): {@code distance} back from {@code end} along the arrival tangent. */
    static Pose2d enhancedApproach(Pose2d end, double tangentDeg, double distance) {
        double t = Math.toRadians(tangentDeg);
        return new Pose2d(end.position.x - distance * Math.cos(t), end.position.y - distance * Math.sin(t), end.heading.toDouble());
    }

    /** The pose FLOWER_APPROACH_IN straight back from a FLOWER intake pose, facing the FLOWER. */
    static Pose2d flowerStaging(Pose2d flower) {
        double h = flower.heading.toDouble();
        return new Pose2d(flower.position.x - FLOWER_APPROACH_IN * Math.cos(h),
                flower.position.y - FLOWER_APPROACH_IN * Math.sin(h), h);
    }

    /** To the staging pose already facing and moving at the FLOWER, then straight in, without stopping. */
    static TrajectoryActionBuilder approachFlower(TrajectoryActionBuilder b, Pose2d flower, VelConstraint vel, AccelConstraint accel) {
        double h = flower.heading.toDouble();
        return b.splineToSplineHeading(flowerStaging(flower), h, vel, accel)
                .splineToConstantHeading(flower.position, h, vel, accel);
    }

    /** Straight back out of a FLOWER, still moving, so the next spline carries on without stopping. */
    static TrajectoryActionBuilder departFlower(TrajectoryActionBuilder b, Pose2d flower, VelConstraint vel, AccelConstraint accel) {
        double h = flower.heading.toDouble(), back = h + Math.PI;
        Vector2d out = new Vector2d(flower.position.x - FLOWER_RAMP_CLEAR_IN * Math.cos(h), flower.position.y - FLOWER_RAMP_CLEAR_IN * Math.sin(h));
        return b.setTangent(back).splineToConstantHeading(out, back, vel, accel);
    }

    /** Heading of the straight line from a pose to a FLOWER's staging pose: RouteOptimizer's start tangent. */
    static double tangentToStaging(Pose2d from, Pose2d flower) {
        Vector2d s = flowerStaging(flower).position;
        return Math.atan2(s.y - from.position.y, s.x - from.position.x);
    }

    static ColorScheme scheme(Color bg, Color body, Color wheel, Color path) {
        return new ColorScheme() {
            @NotNull @Override public Color getUI_MAIN_BG() { return bg; }
            @NotNull @Override public Color getTRAJECTORY_TEXT_COLOR() { return new Color(0, 0, 0); }
            @NotNull @Override public Color getTRAJECTORY_SLIDER_FG() { return path; }
            @NotNull @Override public Color getTRAJECTORY_SLIDER_BG() { return new Color(255, 255, 255); }
            @NotNull @Override public Color getTRAJECTORY_MARKER_COLOR() { return wheel; }
            @Override public boolean isDark() { return false; }
            @NotNull @Override public Color getBOT_BODY_COLOR() { return body; }
            @NotNull @Override public Color getBOT_WHEEL_COLOR() { return wheel; }
            @NotNull @Override public Color getBOT_DIRECTION_COLOR() { return wheel; }
            @NotNull @Override public Color getAXIS_X_COLOR() { return path; }
            @NotNull @Override public Color getAXIS_Y_COLOR() { return path; }
            @Override public double getAXIS_NORMAL_OPACITY() { return 0.7; }
            @Override public double getAXIS_HOVER_OPACITY() { return 0.3; }
            @NotNull @Override public Color getTRAJECTORY_PATH_COLOR() { return path; }
            @NotNull @Override public Color getTRAJECTORY_TURN_COLOR() { return path; }
        };
    }

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity sampleBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints:
                // maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        RoadRunnerBotEntity specimenBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints:
                // maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(new ColorScheme() {
                    @NotNull
                    @Override
                    public Color getUI_MAIN_BG() {
                        return new Color(0, 0, 100);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_TEXT_COLOR() {
                        return new Color(0, 0, 0);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_SLIDER_FG() {
                        return new Color(0, 0, 255);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_SLIDER_BG() {
                        return new Color(255, 255, 255);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_MARKER_COLOR() {
                        return new Color(0, 100, 100);
                    }

                    @Override
                    public boolean isDark() {
                        return false;
                    }

                    @NotNull
                    @Override
                    public Color getBOT_BODY_COLOR() {
                        return new Color(0, 155, 200);
                    }

                    @NotNull
                    @Override
                    public Color getBOT_WHEEL_COLOR() {
                        return new Color(0, 0, 100);
                    }

                    @NotNull
                    @Override
                    public Color getBOT_DIRECTION_COLOR() {
                        return new Color(0, 0, 185);
                    }

                    @NotNull
                    @Override
                    public Color getAXIS_X_COLOR() {
                        return new Color(0, 50, 255);
                    }

                    @NotNull
                    @Override
                    public Color getAXIS_Y_COLOR() {
                        return new Color(0, 50, 255);
                    }

                    @Override
                    public double getAXIS_NORMAL_OPACITY() {
                        return 0.7;
                    }

                    @Override
                    public double getAXIS_HOVER_OPACITY() {
                        return 0.3;
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_PATH_COLOR() {
                        return new Color(0, 80, 255);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_TURN_COLOR() {
                        return new Color(0, 80, 255);
                    }

                })
                .build();

        RoadRunnerBotEntity sampleBot2 = new DefaultBotBuilder(meepMeep)
                // Set bot constraints:
                // maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(new ColorScheme() {
                    @NotNull
                    @Override
                    public Color getUI_MAIN_BG() {
                        return new Color(0, 100, 0);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_TEXT_COLOR() {
                        return new Color(0, 0, 0);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_SLIDER_FG() {
                        return new Color(0, 255, 0);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_SLIDER_BG() {
                        return new Color(255, 255, 255);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_MARKER_COLOR() {
                        return new Color(0, 100, 20);
                    }

                    @Override
                    public boolean isDark() {
                        return false;
                    }

                    @NotNull
                    @Override
                    public Color getBOT_BODY_COLOR() {
                        return new Color(0, 155, 0);
                    }

                    @NotNull
                    @Override
                    public Color getBOT_WHEEL_COLOR() {
                        return new Color(0, 50, 0);
                    }

                    @NotNull
                    @Override
                    public Color getBOT_DIRECTION_COLOR() {
                        return new Color(0, 100, 0);
                    }

                    @NotNull
                    @Override
                    public Color getAXIS_X_COLOR() {
                        return new Color(0, 200, 50);
                    }

                    @NotNull
                    @Override
                    public Color getAXIS_Y_COLOR() {
                        return new Color(0, 200, 50);
                    }

                    @Override
                    public double getAXIS_NORMAL_OPACITY() {
                        return 0.7;
                    }

                    @Override
                    public double getAXIS_HOVER_OPACITY() {
                        return 0.3;
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_PATH_COLOR() {
                        return new Color(0, 255, 0);
                    }

                    @NotNull
                    @Override
                    public Color getTRAJECTORY_TURN_COLOR() {
                        return new Color(0, 255, 0);
                    }

                })
                .build();

        RoadRunnerBotEntity twoTipNewBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(100, 50, 0), new Color(255, 140, 0), new Color(120, 60, 0), new Color(255, 150, 0)))
                .build();

        RoadRunnerBotEntity twoTipNoTipBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(0, 30, 100), new Color(40, 110, 240), new Color(0, 30, 100), new Color(70, 140, 255)))
                .build();

        RoadRunnerBotEntity threeTipNewBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(100, 0, 0), new Color(220, 30, 30), new Color(100, 0, 0), new Color(255, 40, 40)))
                .build();

        RoadRunnerBotEntity preloadBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(60, 0, 90), new Color(150, 60, 220), new Color(60, 0, 90), new Color(170, 80, 255)))
                .build();

        RoadRunnerBotEntity parkBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(0, 80, 20), new Color(40, 200, 80), new Color(0, 80, 20), new Color(80, 255, 120)))
                .build();

        RoadRunnerBotEntity leftPreloadBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(90, 70, 0), new Color(230, 190, 30), new Color(90, 70, 0), new Color(255, 215, 60)))
                .build();

        RoadRunnerBotEntity twoTipAutoBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(0, 70, 80), new Color(0, 200, 220), new Color(0, 70, 80), new Color(0, 230, 255)))
                .build();

        RoadRunnerBotEntity flowerFirstBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(90, 0, 40), new Color(255, 80, 160), new Color(90, 0, 40), new Color(255, 110, 180)))
                .build();

        RoadRunnerBotEntity enhancedBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(90, 70, 0), new Color(255, 200, 30), new Color(90, 70, 0), new Color(255, 215, 60)))
                .build();

        RoadRunnerBotEntity turretTipBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(90, 0, 70), new Color(230, 40, 190), new Color(90, 0, 70), new Color(255, 70, 220)))
                .build();

        RoadRunnerBotEntity turretNoTipBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(50, 50, Math.toRadians(180), Math.toRadians(180), 15)
                .setColorScheme(scheme(new Color(0, 80, 30), new Color(60, 210, 90), new Color(0, 80, 30), new Color(90, 255, 120)))
                .build();

        AccelConstraint highMode = (robotPose, _path, _disp) -> {
            return new MinMax(-10, 50);
        };
        Pose2d basket = new Pose2d(-55, -55, Math.toRadians(45));

        AccelConstraint smartScore = (robotPose, _path, _disp) -> {
            if (robotPose.position.x.value() < -30.0) {
                return new MinMax(-5, 5);
            } else {
                return new MinMax(-120, 120);
            }
        };
        AccelConstraint intakeAccel = (robotPose, _path, _disp) -> {
            if (robotPose.position.y.value() < -42.0) {
                return new MinMax(-10, 22);
            } else {
                return new MinMax(-30, 50);
            }
        };
        VelConstraint intakeVel = (robotPose, _path, _disp) -> {
            if (robotPose.position.x.value() > 50.0) {
                return 15;
            } else {
                return 60;
            }
        };

        VelConstraint fastShootVel = (robotPose, _path, _disp) -> {
            return 65;
        };

        VelConstraint parkTurnVel = (robotPose, _path, _disp) -> {
            return 25;
        };


        // Red side (Hive-up side start)
        /*sampleBot.runAction(sampleBot.getDrive().actionBuilder(new Pose2d(61, -12, Math.toRadians(180)))
                .lineToX(55)
                    .waitSeconds(1.5)
                    .setReversed(false)
                .splineToLinearHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), intakeVel)
                    .setReversed(true)
                .splineToLinearHeading(new Pose2d(20, -48, Math.toRadians(360)), Math.toRadians(-180), fastShootVel)
                .splineToLinearHeading(new Pose2d(-33, -44, Math.toRadians(360)), Math.toRadians(170), fastShootVel)
                .splineToLinearHeading(new Pose2d(-54, -12, Math.toRadians(360)), Math.toRadians(-220), new TranslationalVelConstraint(45))
                    .waitSeconds(1.5)
                    .setReversed(false)
                .lineToXLinearHeading(-58, Math.toRadians(180), new VelConstraint() {
                    @Override
                    public double maxRobotVel(@NotNull Pose2dDual<Arclength> pose2dDual, @NotNull PosePath posePath, double v) {
                        return 4;
                    }
                })
                    .waitSeconds(5)
                .lineToXLinearHeading(-54, Math.toRadians(360))
                    .waitSeconds(2)
                .splineToSplineHeading(new Pose2d(-50, -17, Math.toRadians(-90)), Math.toRadians(-90), parkTurnVel)
                .splineToLinearHeading(new Pose2d(-50, -57, Math.toRadians(-90)), Math.toRadians(-90), new TranslationalVelConstraint(70))
                //.splineToLinearHeading(new Pose2d(-35, -63, Math.toRadians(-90)), Math.toRadians(-90))
                                //.splineToLinearHeading()
                //.splineToSplineHeading()
                .build());*/
        /*sampleBot.runAction(sampleBot.getDrive().actionBuilder(new Pose2d(61, -12, Math.toRadians(180)))
                        .waitSeconds(4)
                .splineToLinearHeading(new Pose2d(55, -25, Math.toRadians(180)), Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(-32, -58, Math.toRadians(180)), Math.toRadians(190))
                .build());*/

        // Red side (Hive-up side start) -- MAX SPEED (green bot)
        // Same waypoints, headings, tangents, and waits as the original. intakeVel is untouched.
        // Every limit is the real robot's (MecanumDrive PARAMS), not MeepMeep's 15" / 50 in/s default bot.
        double TRACK_WIDTH = 0.00303299391 * 3990.098938918289;           // inPerTick * trackWidthTicks
        double LATERAL_MULT = 0.00303299391 / 0.0023898724154397585;      // inPerTick / lateralInPerTick
        double MAX_WHEEL_VEL = 64;      // in/s. kS/kV top out ~68 in/s at 12 V; 64 keeps a sliver for feedback
        double MAX_PATH_ACCEL = 100;    // in/s^2 on straight drives (~0.26 g)
        double MAX_WHEEL_ACCEL = 120;   // in/s^2 per wheel, shared between driving, strafing, and turning
        double MAX_LATERAL_ACCEL = 150; // in/s^2 cornering grip before the mecanum slides off the path
        MecanumKinematics robotKinematics = new MecanumKinematics(TRACK_WIDTH, LATERAL_MULT);

        // Slow down in tight curves: v <= sqrt(a_lat / curvature). Without this the curve into the hive
        // asks for ~0.85 g of sideways grip at full speed.
        VelConstraint cornerVel = (robotPose, posePath, disp) -> {
            double curvature = posePath.get(disp, 3).position.drop(2).value().norm();
            return curvature < 1e-6 ? 1e9 : Math.sqrt(MAX_LATERAL_ACCEL / curvature);
        };
        // Wheel speed covers turning too (omega * track width), so no separate angular cap is needed:
        // the robot spins as fast as the wheels allow (~265 deg/s).
        // Slow down where the turn rate changes quickly (SplineHeading): that term is v^2 * d2(heading)/ds2 and
        // the accel limit can't see it, so without this a spline-heading spin asks for ~4x the wheel accel.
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
        // Intake slow zone is only the corner now (same y < -42 region as intakeAccel). With the start at
        // x = 61, intakeVel's x > 50 check kept the WHOLE run down the wall at 15 in/s.
        double INTAKE_ZONE_Y = -42; // slow below this y (and x > 50)
        double INTAKE_VEL = 15;     // in/s while intaking
        VelConstraint cornerIntakeVel = (robotPose, _path, _disp) -> {
            boolean inIntakeZone = robotPose.position.x.value() > 50.0 && robotPose.position.y.value() < INTAKE_ZONE_Y;
            return inIntakeZone ? INTAKE_VEL : 60;
        };
        VelConstraint maxIntakeVel = new MinVelConstraint(Arrays.asList(cornerIntakeVel, maxVel));
        // 2-tip autos: GARDEN entered from the TOP (straight down x = 61), slow only below y = -48.
        VelConstraint gardenVel = new MinVelConstraint(Arrays.asList(
                (VelConstraint) (robotPose, _path, _disp) -> robotPose.position.x.value() > 50.0 && robotPose.position.y.value() < -48 ? 15 : 60, maxVel));

        // Accel limit that knows how hard the wheels are working. Straight driving gets the full
        // MAX_PATH_ACCEL; strafing (lateral multiplier) and turning (heading change per inch * track width)
        // make each inch of path cost more wheel travel, so accel drops to keep the wheels at MAX_WHEEL_ACCEL.
        // A flat ProfileAccelConstraint lets the 180 deg spins demand ~10x the wheel accel the motors have.
        AccelConstraint maxAccel = (robotPose, posePath, disp) -> {
            Vector2d travel = robotPose.heading.value().inverse().times(robotPose.position.drop(1).value());
            double turnPerInch = Math.abs(robotPose.heading.velocity().value());
            double wheelPerInch = Math.abs(travel.x) + LATERAL_MULT * Math.abs(travel.y) + turnPerInch * TRACK_WIDTH;
            double accel = Math.min(MAX_PATH_ACCEL, MAX_WHEEL_ACCEL / wheelPerInch);
            return new MinMax(-accel, accel);
        };

        /*sampleBot.runAction(sampleBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(2.5)
                    .setTangent(Math.toRadians(-155)) // leave down-and-in instead of straight at the center: shorter loop
                .splineToSplineHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), maxIntakeVel, maxAccel)
                    .setReversed(true)
                .splineToLinearHeading(new Pose2d(20, -48, Math.toRadians(360)), Math.toRadians(-180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-33, -44, Math.toRadians(360)), Math.toRadians(170), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-52, -16, Math.toRadians(360)), Math.toRadians(-220), maxVel, maxAccel)
                    .waitSeconds(1.5)
                // Flower: turn first, then move, as ONE connected trajectory (no stop between turn and move).
                // SplineHeading -> ConstantHeading is the only pairing Road Runner joins without stopping; a
                // LinearHeading turn has a turn-rate jump at the join, which forces a stop. The turn finishes in
                // the first ~30% of the move (shorter splits spike the wheels). Turns through -90 as before.
                    .setTangent(Math.toRadians(-172))
                .splineToSplineHeading(new Pose2d(-52.6, -17.5, Math.toRadians(180)), Math.toRadians(-112), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(-55, -22), Math.toRadians(-82), maxVel, maxAccel)
                    .waitSeconds(5)
                // Back to shoot: move first, then turn over the last ~30%, again one connected trajectory.
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(-54, -16.1), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(360)), Math.toRadians(90), maxVel, maxAccel)
                    .waitSeconds(2)
                // Park facing forward (90 deg, red perspective). One straight strafe with the 90 deg turn spread
                // over the whole drive: ~0.4 s faster than turning first/last or in a separate stage.
                .strafeToLinearHeading(new Vector2d(-50, -57), Math.toRadians(90), maxVel, maxAccel)
                .build());*/

//        // Red side (Hive-up side start) -- 2 TIP, current speed-optimised version (Biobuzz_2_Tip_HiveAuto,
//        // nominal run: the preload tips the RIGHT CELL, so the wall set and flower one go LEFT).
//        // Wall set runs reversed (heading 360 while travelling -x = driving straight BACKWARD to the left side).
//        // Park is the route RouteOptimizer picks: one smooth spline with the 90 deg turn spread over the drive
//        // (1.71 s vs 1.78 s for the old strafe).
//        sampleBot.runAction(sampleBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
//                    .waitSeconds(2)   // preload volley into the RIGHT CELL (+ up to 1 s more if its tip has not started)
//                    .setTangent(Math.toRadians(-155))
//                .splineToSplineHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), maxIntakeVel, maxAccel)
//                    .setReversed(true)
//                .splineToLinearHeading(new Pose2d(20, -48, Math.toRadians(360)), Math.toRadians(-180), maxVel, maxAccel)
//                .splineToLinearHeading(new Pose2d(-33, -44, Math.toRadians(360)), Math.toRadians(170), maxVel, maxAccel)
//                .splineToLinearHeading(new Pose2d(-52, -16, Math.toRadians(360)), Math.toRadians(-220), maxVel, maxAccel)
//                    .waitSeconds(1)   // shot point LEFT: wall-set volley
//                    .setTangent(Math.toRadians(-172))
//                .splineToSplineHeading(new Pose2d(-52.6, -17.5, Math.toRadians(180)), Math.toRadians(-112), maxVel, maxAccel)
//                .splineToConstantHeading(new Vector2d(-55, -22), Math.toRadians(-82), maxVel, maxAccel)
//                    .waitSeconds(3.4) // collectFromFlower(3), starting 0.4 s after arriving (ramp deployed on the way)
//                    .setTangent(Math.toRadians(90))
//                .splineToConstantHeading(new Vector2d(-54, -16.1), Math.toRadians(90), maxVel, maxAccel)
//                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(360)), Math.toRadians(90), maxVel, maxAccel)
//                    .waitSeconds(1)   // shot point LEFT: flower-one volley (second TIP)
//                    .setTangent(Math.atan2(-57 - -14, -50 - -52))
//                .splineToSplineHeading(new Pose2d(-50, -57, Math.toRadians(90)), Math.atan2(-57 - -14, -50 - -52), maxVel, maxAccel)
//                .build());

        // Red side (Hive-up side start) -- 2 TIP (Biobuzz_2_Tip_HiveAuto), PRELOAD TIPS (normal run).
        // OLD PATH (white bot), before the head-on FLOWER approach. The NEW path (orange bot) follows it.
        // Wall set is shot at an ANGLE at the end of the wall-set run instead of driving up to (-52, -16):
        // (-53.48, -43.82) heading 30 = 49.05 in from the LEFT CELL opening (same distance as the proven shot,
        // so 1600 tps holds), 30 deg off its facing, aimed at its centre. Flower one, back to (-52, -14) for the
        // 8th pollen (TIP 2), then FLOWER 2 as a backup: if any pollen missed, its 4 make the LEFT CELL tip; if
        // TIP 2 already happened the robot holds them. Park 6 in deep in the LOADING ZONE. Parked ~26.5 s.
        Pose2d leftNear2 = new Pose2d(-53.48, -43.82, Math.toRadians(30));
        Pose2d flowerOne2 = new Pose2d(-55, -22, Math.toRadians(180));
        Pose2d flowerTwo2 = new Pose2d(24, -55, Math.toRadians(-90));
        Vector2d park2 = new Vector2d(-49.5, -58);
        double laToF1 = Math.atan2(flowerOne2.position.y - leftNear2.position.y, flowerOne2.position.x - leftNear2.position.x);
        double f2ToLa = Math.atan2(leftNear2.position.y - flowerTwo2.position.y, leftNear2.position.x - flowerTwo2.position.x);
        double laToPark = Math.atan2(park2.y - leftNear2.position.y, park2.x - leftNear2.position.x);
        sampleBot.runAction(sampleBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(2)    // preload volley into the RIGHT CELL (TIP 1)
                    .setTangent(Math.toRadians(-155))
                .splineToSplineHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), maxIntakeVel, maxAccel)
                    .waitSeconds(0.25) // let the last GARDEN pollen in; rollers run 2.1 s in -> arrival (3.7 s)
                    .setReversed(true) // drive straight BACKWARD along the bottom of the field
                .splineToLinearHeading(new Pose2d(20, -48, Math.toRadians(360)), Math.toRadians(-180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-33, -44, Math.toRadians(360)), Math.toRadians(170), maxVel, maxAccel)
                .splineToSplineHeading(leftNear2, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(1)    // angled wall-set volley, LEFT CELL
                    .setTangent(laToF1)
                .splineToSplineHeading(flowerOne2, laToF1, maxVel, maxAccel)
                    .waitSeconds(3.4)  // collectFromFlower(3), 0.4 s after arriving
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(-54, -16.1), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(360)), Math.toRadians(90), maxVel, maxAccel)
                    .waitSeconds(1)    // FLOWER 1 volley: 8th pollen -> TIP 2
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(-4, -38, Math.toRadians(-10)), Math.toRadians(0), maxVel, maxAccel)
                .splineToSplineHeading(flowerTwo2, Math.toRadians(-90), maxVel, maxAccel)
                    .waitSeconds(3)    // collectFromFlower(3)
                    .setTangent(f2ToLa) // back to the angled pose driving BACKWARD (heading ~-8 on the long run)
                .splineToSplineHeading(new Pose2d(new Vector2d((flowerTwo2.position.x + leftNear2.position.x) / 2,
                        (flowerTwo2.position.y + leftNear2.position.y) / 2), f2ToLa - Math.PI), f2ToLa, maxVel, maxAccel)
                .splineToSplineHeading(leftNear2, f2ToLa, maxVel, maxAccel)
                    .waitSeconds(1)    // backup volley (only if the LEFT CELL is still up)
                    .setTangent(laToPark)
                .splineToSplineHeading(new Pose2d(park2, Math.toRadians(90)), laToPark, maxVel, maxAccel)
                .build());

        // 2 TIP, NEW PATH (orange bot) - exactly what Biobuzz_2_Tip_HiveAuto now drives, same run as above.
        // Both FLOWER legs end on the staging pose FLOWER_APPROACH_IN in out from the FLOWER, already facing it,
        // then drive straight in without stopping; the ramp is lowered when each leg starts.
        //   FLOWER 1: kit.flowerRoute(leftNear, flowerOne) - RouteOptimizer picks route M: (1.94 s, was 1.47 s).
        //   FLOWER 2: waypoint moved from (-4, -38, -10) to (0, -41, -15) so the turn to -90 finishes before the
        //             straight run (2.90 s, was 2.61 s), with the same 4.3 in HIVE gap.
        // Every leg away from a FLOWER backs straight out FLOWER_RAMP_CLEAR_IN first with the ramp still down, and
        // the ramp goes up once clear, so it never swings up into the FLOWER. Parked ~1.3 s later than the old path.
        // Angled LEFT shot moved up 3.8 in along the same 49.05 in circle round the LEFT opening (-11.00, -19.30),
        // still aimed at its centre, so the fixed flywheel speed is unchanged.
        Pose2d leftNearHi = new Pose2d(-55.46, -40.00, Math.toRadians(25.0));
        TrajectoryActionBuilder twoTip = twoTipNewBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S + TIP_SEEN_AFTER_PRELOAD_S)    // preload into the RIGHT CELL, then its tip start is seen (TIP 1)
                    .setTangent(Math.toRadians(-135))   // turn to face down, then straight down x = 61 into the GARDEN
                .splineToSplineHeading(new Pose2d(60, -36, Math.toRadians(270)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -48), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -61), Math.toRadians(-90), gardenVel, maxAccel)
                    .waitSeconds(0.25)  // WALL_SET_DWELL_S
                    .setTangent(Math.toRadians(135))
                .splineToSplineHeading(new Pose2d(30, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-33, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(leftNearHi, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)    // angled wall-set volley, LEFT CELL
                    .setTangent(tangentToStaging(leftNearHi, flowerOne2));
        twoTip = approachFlower(twoTip, flowerOne2, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME); // collectFromFlower, from arrival
        // Leave FLOWER 1 straight back 8 in (ramp still down), ramp up, then on to the shot (1.71 s, was 1.66 s).
        twoTip = departFlower(twoTip, flowerOne2, maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(155), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)    // FLOWER 1 volley: 8th pollen -> TIP 2
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(0, -41, Math.toRadians(-15)), Math.toRadians(-15), maxVel, maxAccel);
        twoTip = approachFlower(twoTip, flowerTwo2, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)    // collectFromFlower
                // flowerTwoToLeftNear (prebuilt): straight back 8 in to (24, -47) without stopping, then via (6, -42)
                // and (-30, -40), above a partner parked in the LOADING ZONE, into the angled LEFT shot (2.92 s, was 3.10)
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(24, -47), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(6, -42, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-30, -40, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(leftNearHi, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)    // safety volley at LEFT, always fired (every volley after the preload is a plain volley)
                    .setTangent(Math.toRadians(-60))    // parkFromNear (1.10 s)
                .splineToSplineHeading(new Pose2d(park2, Math.toRadians(90)), Math.toRadians(-90), maxVel, maxAccel);
        twoTipNewBot.runAction(twoTip.build());

        // Same auto, PRELOAD DOES NOT TIP: wall set is shot at the RIGHT CELL from the angled pose near the corner
        // (56.69, -40.01, 155) - that is TIP 1 - then FLOWER 2 and FLOWER 1 both go LEFT (4 + 4 = 8 -> TIP 2).
        // Parked ~26.2 s before the head-on FLOWER approach (both FLOWER legs are now RouteOptimizer routes M:
        // through the staging pose: FLOWER 2 1.98 s, was 1.71 s; FLOWER 1 1.94 s, was 1.47 s).
        // Blue bot. Waits the full TIP_START_WAIT_S after the preload before leaving.
        Pose2d rightNear2 = new Pose2d(56.69, -40.01, Math.toRadians(155));
        TrajectoryActionBuilder noTip = twoTipNoTipBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S + TIP_START_WAIT_S)    // preload + full wait for a tip that does not start
                    .setTangent(Math.toRadians(-135))   // turn to face down, then straight down x = 61 into the GARDEN
                .splineToSplineHeading(new Pose2d(60, -36, Math.toRadians(270)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -48), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -61), Math.toRadians(-90), gardenVel, maxAccel)
                    .waitSeconds(0.25)  // WALL_SET_DWELL_S
                    .setTangent(Math.toRadians(100))
                .splineToSplineHeading(rightNear2, Math.toRadians(90), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)    // angled wall-set volley, RIGHT CELL -> TIP 1
                    .setTangent(tangentToStaging(rightNear2, flowerTwo2));
        noTip = approachFlower(noTip, flowerTwo2, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)    // collectFromFlower
                // flowerTwoToLeftNear (prebuilt): straight back 8 in to (24, -47) without stopping, then via (6, -42)
                // and (-30, -40), above a partner parked in the LOADING ZONE, into the angled LEFT shot (2.92 s, was 3.10)
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(24, -47), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(6, -42, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-30, -40, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(leftNearHi, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)    // FLOWER 2 volley, LEFT CELL
                    .setTangent(tangentToStaging(leftNearHi, flowerOne2));
        noTip = approachFlower(noTip, flowerOne2, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME);    // collectFromFlower, from arrival
        // kit.routeFromFlower(flowerOne, leftNear): straight back 8 in (ramp up once clear), then on to the
        // angled LEFT shot in one motion - RouteOptimizer route M: (1.97 s). Shooting here instead of at
        // (-52,-14) makes park a 1.01 s hop (was 1.86 s): ~0.6 s saved.
        Vector2d f1Out = new Vector2d(flowerOne2.position.x + FLOWER_RAMP_CLEAR_IN, flowerOne2.position.y);
        double f1ToLn = Math.atan2(leftNearHi.position.y - f1Out.y, leftNearHi.position.x - f1Out.x);
        noTip = departFlower(noTip, flowerOne2, maxVel, maxAccel)
                .splineToSplineHeading(leftNearHi, f1ToLn, maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)    // FLOWER 1 volley at LEFT from the angled pose
                    .setTangent(Math.toRadians(-60))    // parkFromNear (1.10 s)
                .splineToSplineHeading(new Pose2d(park2, Math.toRadians(90)), Math.toRadians(-90), maxVel, maxAccel);
        twoTipNoTipBot.runAction(noTip.build());


        // Red side (Hive-down side start)
        // Field (BIOBUZZ manual TU02/TU03 + Event Field Setup Guide): red AUTO side is y < 0 (G402), so the robot
        // body stays below y = 0. Red HIVE CELLS sit either side of the 49.46 x 38.95 in frame at the center; the
        // audience-side (x > 0) CELL starts up and each TIP flips which CELL is up, so shots alternate sides.
        // FLOWER next to the start is on the left wall at about (-70, -24).
        // 3-TIP, alliance-preload compatible (mirrors Biobuzz3Tip_AlliancePreLoad_Compatible). Waits are the real
        // action times, so this timeline matches the robot: 29.5 s of the 30 s AUTO. Partner parks at (-32, -58).
        // Two 180-degree turns aim 0.5-1 degree off on purpose: an exact 180 is a tie Road Runner breaks on
        // floating-point rounding, which can flip the turn direction (and its time) when an earlier path changes.
        /*sampleBot2.runAction(sampleBot2.getDrive().actionBuilder(new Pose2d(-65, -11, Math.toRadians(0)))
                // Reposition to the left shooting pose DURING the 5 s wait (pull off the wall first so the bottom
                // edge stays clear of FLOWER 1), so the preload goes at 5.0 s and FLOWER 1 is a short hop away
                    .setTangent(Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-52, -14), Math.toRadians(-75), maxVel, maxAccel)
                    .waitSeconds(4.2) // preload shot starts at 5.02 s, after the partner's preload TIP
                    .waitSeconds(1)   // transfer: shoot preloads, left CELL
                // FLOWER 1: one connected spline, turning through -90 (1.20 s; the old U-turn off the wall was 1.98 s)
                    .setTangent(Math.toRadians(-30))
                .splineToSplineHeading(new Pose2d(-55, -22, Math.toRadians(-179.5)), Math.toRadians(210), maxVel, maxAccel)
                    .waitSeconds(3)   // collectFromFlower(3), starts on arrival
                // Back to the left shooting pose turning through +90, swinging away from the FLOWER (1.29 s, was 1.61 s)
                    .setTangent(Math.toRadians(40))
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(165), maxVel, maxAccel)
                    .waitSeconds(1)   // transfer: shoot FLOWER 1 pollen, left CELL (TIP -> right CELL up)
                // FLOWER 2 (red alliance wall at x = 24): under the HIVE frame (2.8 in) above the parked partner
                // (2.8 in), arriving head-on
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(-4, -38, Math.toRadians(-10)), Math.toRadians(0), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(24, -55, Math.toRadians(-90)), Math.toRadians(-90), maxVel, maxAccel)
                    .waitSeconds(3)   // collectFromFlower(3), starts on arrival
                // Back off the wall to the right shooting pose, turning -90 -> -179.5
                    .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(61, -14, Math.toRadians(-179.5)), Math.toRadians(15), maxVel, maxAccel)
                    .waitSeconds(1)   // transfer: shoot FLOWER 2 pollen, right CELL (TIP -> left CELL up)
                // Corner GARDEN pollen, same path as before. collect(2.5) starts 2.1 s into this spline: 0.4 s before
                // the first pollen contact (2.52 s), through the last contact (2.93 s), and 1.7 s past it.
                    .setTangent(Math.toRadians(-155))
                .splineToSplineHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), maxIntakeVel, maxAccel)
                    .setReversed(true)
                // Run to the left shooting pose along the bottom of the frame (3.1 in), clearing the partner (3.0 in)
                .splineToLinearHeading(new Pose2d(20, -37, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-24, -37, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-52, -16, Math.toRadians(360)), Math.toRadians(120), maxVel, maxAccel)
                    .waitSeconds(1)   // transfer: shoot corner pollen, left CELL
                // Park facing forward, partly in the LOADING ZONE, 3 in from the partner: square past the FLOWER, then turn
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(-50, -26, Math.toRadians(20)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-53.5, -57, Math.toRadians(90)), Math.toRadians(-90), maxVel, maxAccel)
                .build());*/

        // OLD PATH (green bot), before the head-on FLOWER approach. The NEW path (red bot) follows it.
        // 3-TIP, HIVE-detection version (Biobuzz3Tip_HiveAuto), nominal run with the alliance wait at its
        // 4.2 s maximum. Same as the old path up to the right shooting pose; then the wall set is shot from an
        // ANGLED pose instead of driving back up to (61, -14):
        //   - the angled pose is 49.05 in from the RIGHT CELL opening centre (12.232, -19.277) - exactly the
        //     distance of the proven (61, -14) shot, so the fixed 1600 tps flywheel speed still fits - but 25 deg
        //     round from the opening's facing toward the wall set: (56.69, -40.01), heading 155 = aimed dead at
        //     the opening centre (the opening still presents 18.1 of its 20 in);
        //   - off the wall it swings out through (58, -48) first, so the 165 deg turn never brings a corner of the
        //     15 x 18 robot within 1 in of the wall;
        //   - park: partly in the LOADING ZONE on its nearer (right) side, 6 in deep in x and y, heading 180,
        //     clear of a partner parked left of x = -31. RouteOptimizer route M: (2.24 s).
        // Timeline: right-pose volley ends 20.96, wall set 25.65, volley 26.65, parked 28.89 s.
        Pose2d nearShot3 = new Pose2d(56.69, -40.01, Math.toRadians(155));
        Vector2d parkClose = new Vector2d(-21, -59.5);
        double toPark = Math.atan2(parkClose.y - nearShot3.position.y, parkClose.x - nearShot3.position.x);
        sampleBot2.runAction(sampleBot2.getDrive().actionBuilder(new Pose2d(-65, -11, Math.toRadians(0)))
                    .setTangent(Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-52, -14), Math.toRadians(-75), maxVel, maxAccel)
                    .waitSeconds(4.2) // alliance wait (ends early once the LEFT CELL is up and at rest)
                    .waitSeconds(1)   // preload volley, LEFT CELL
                    .setTangent(Math.toRadians(-30))
                .splineToSplineHeading(new Pose2d(-55, -22, Math.toRadians(-179.5)), Math.toRadians(210), maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)   // collectFromFlower (ramp deployed during the turn)
                    .setTangent(Math.toRadians(40))
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(165), maxVel, maxAccel)
                    .waitSeconds(1)   // shot point LEFT: FLOWER 1 volley (8th pollen -> TIP, RIGHT CELL up)
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(-4, -38, Math.toRadians(-10)), Math.toRadians(0), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(24, -55, Math.toRadians(-90)), Math.toRadians(-90), maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)   // collectFromFlower
                    .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(61, -14, Math.toRadians(-179.5)), Math.toRadians(15), maxVel, maxAccel)
                    .waitSeconds(1)   // shot point RIGHT: FLOWER 2 volley
                    .setTangent(Math.toRadians(-155))
                .splineToSplineHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), maxIntakeVel, maxAccel)
                    .waitSeconds(0.25) // let the last GARDEN pollen in (collect(2.5) runs 2.1 -> 4.6 s into this leg)
                    .setTangent(Math.atan2(10, -4))
                .splineToSplineHeading(new Pose2d(58, -48, Math.toRadians(30)), Math.toRadians(105.57), maxVel, maxAccel)
                .splineToSplineHeading(nearShot3, Math.atan2(nearShot3.position.y + 48, nearShot3.position.x - 58), maxVel, maxAccel)
                    .waitSeconds(1)   // angled volley into the RIGHT CELL (8th pollen -> third TIP)
                    .setTangent(toPark)
                .splineToSplineHeading(new Pose2d(new Vector2d((nearShot3.position.x + parkClose.x) / 2, (nearShot3.position.y + parkClose.y) / 2),
                        toPark + Math.toRadians(360)), toPark, maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(parkClose, Math.toRadians(180)), toPark, maxVel, maxAccel)
                .build());

        // 3 TIP, NEW PATH (red bot) - exactly what Biobuzz3Tip_HiveAuto now drives, same nominal run as above.
        //   FLOWER 1: start tangent -30 -> -32, then the staging pose 6 in out and straight in (1.60 s, was 1.20 s);
        //             the ramp is lowered at the start of the leg, 1.22 s before the straight run.
        //   FLOWER 2: waypoint (-4, -38, -10) -> (0, -41, -15), ramp lowered there, then staging + straight in
        //             (2.90 s, was 2.61 s). Same 4.3 in HIVE gap.
        //   Leaving FLOWER 1: straight back 8 in with the ramp down, ramp up, then to the shot (1.71 s, was 1.28 s).
        //   Leaving FLOWER 2 already backs straight out 8 in, so that leg is unchanged.
        // Nominal timeline ~1.1 s later: parked ~30.0 s at the longest alliance wait (was 28.89). On the robot the
        // budget checks will drop or shorten the wall set when the alliance wait runs long; the park watchdog still parks.
        Pose2d flowerOne3 = new Pose2d(-55, -22, Math.toRadians(-179.5));
        Pose2d flowerTwo3 = new Pose2d(24, -55, Math.toRadians(-90));
        TrajectoryActionBuilder threeTip = threeTipNewBot.getDrive().actionBuilder(new Pose2d(-65, -11, Math.toRadians(0)))
                    .setTangent(Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-52, -14), Math.toRadians(-75), maxVel, maxAccel)
                    .waitSeconds(4.2) // alliance wait (ends early once the LEFT CELL is up and at rest)
                    .waitSeconds(VOLLEY_S)   // preload volley, LEFT CELL
                    .setTangent(Math.toRadians(-32));
        threeTip = approachFlower(threeTip, flowerOne3, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME);  // collectFromFlower
        // Leave FLOWER 1 straight back 8 in (ramp still down), ramp up, then on to the shot (1.71 s, was 1.28 s).
        threeTip = departFlower(threeTip, flowerOne3, maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(155), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // shot point LEFT: FLOWER 1 volley (8th pollen -> TIP, RIGHT CELL up)
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(0, -41, Math.toRadians(-15)), Math.toRadians(-15), maxVel, maxAccel);
        threeTip = approachFlower(threeTip, flowerTwo3, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)   // collectFromFlower
                    .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(61, -14, Math.toRadians(-179.5)), Math.toRadians(15), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // shot point RIGHT: FLOWER 2 volley
                    .setTangent(Math.toRadians(-155))
                .splineToSplineHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), maxIntakeVel, maxAccel)
                    .waitSeconds(0.25)
                    .setTangent(Math.atan2(10, -4))
                .splineToSplineHeading(new Pose2d(58, -48, Math.toRadians(30)), Math.toRadians(105.57), maxVel, maxAccel)
                .splineToSplineHeading(nearShot3, Math.atan2(nearShot3.position.y + 48, nearShot3.position.x - 58), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // angled volley into the RIGHT CELL (8th pollen -> third TIP)
                    .setTangent(toPark)
                .splineToSplineHeading(new Pose2d(new Vector2d((nearShot3.position.x + parkClose.x) / 2, (nearShot3.position.y + parkClose.y) / 2),
                        toPark + Math.toRadians(360)), toPark, maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(parkClose, Math.toRadians(180)), toPark, maxVel, maxAccel);
        threeTipNewBot.runAction(threeTip.build());


        // Blue side
        /*sampleBot2.runAction(sampleBot2.getDrive().actionBuilder(new Pose2d(5, 12, Math.toRadians(180)))
                .lineToX(55)
                    .waitSeconds(2)
                    .setReversed(false)
                .splineToLinearHeading(new Pose2d(62, -58, Math.toRadians(360)), Math.toRadians(25), intakeVel)
                    .setReversed(true)
                .splineToLinearHeading(new Pose2d(-26, -40, Math.toRadians(360)), Math.toRadians(170), new TranslationalVelConstraint(55))
                .splineToLinearHeading(new Pose2d(-54, -12, Math.toRadians(360)), Math.toRadians(-220), new TranslationalVelConstraint(45))
                    .waitSeconds(2)
                .lineToXLinearHeading(-58, Math.toRadians(180))
                    .waitSeconds(5)
                .lineToXLinearHeading(-54, Math.toRadians(360))
                    .waitSeconds(2)
                .strafeToConstantHeading(new Vector2d(-38, -55), new TranslationalVelConstraint(60))
                //.splineToLinearHeading(new Pose2d(-35, -63, Math.toRadians(-90)), Math.toRadians(-90))
                                //.splineToLinearHeading()
                //.splineToSplineHeading()
                .build());*/

        // PRELOAD AUTO (purple) - exactly Biobuzz_PreLoad_Auto. Start (61, -14, 180) on the RIGHT wall; the
        // preload is shot from there at the RIGHT CELL (kit.preloadShot: flywheel spin-up, up to PRELOAD_SPINUP_S, then one
        // cycle). Park in the LOADING ZONE facing straight forward (90), turning from 180 after passing under the
        // HIVE and backing the last stretch straight down: (-32, -61, 90) = fully inside left-to-right, 9 in deep,
        // 2 in off the wall, 2.5 in clear of a 2-tip partner parked on the left. 3.31 s, 9.2 in clear of the HIVE.
        preloadBot.runAction(preloadBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S)   // preload: spin-up + one cycle, RIGHT CELL
                    .setTangent(Math.toRadians(-130))
                // leaves the start at ~40 deg so the robot never slides along the field wall, then turns 180 -> 90
                .splineToSplineHeading(new Pose2d(-5, -48, Math.toRadians(180)), Math.toRadians(-180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-32, -61, Math.toRadians(90)), Math.toRadians(-90), maxVel, maxAccel)
                .build());

        // PARK AUTO (green) - exactly Biobuzz_Park_Auto. Starts facing forward (90) with its back touching the
        // bottom wall, centred on the tile to the LEFT of the LOADING ZONE: (-60, -63, 90). Drives 4 in forward
        // off the wall, then strafes right to the zone's centre (-36, -59, 90): fully inside left-to-right with
        // 4.5 in to spare on each side, 7 in deep into it, back 4 in off the wall.
        parkBot.runAction(parkBot.getDrive().actionBuilder(new Pose2d(-60, -63, Math.toRadians(90)))
                .lineToY(-59)
                .strafeTo(new Vector2d(-36, -59))
                .build());

        // LEFT PRELOAD AUTO (yellow) - exactly Biobuzz_Left_PreLoad_Auto, for an alliance partner that shoots from
        // the RIGHT. Start (-65, -11, 0) on the LEFT wall (same start as Biobuzz3Tip_AlliancePreLoad_Compatible),
        // drive to the proven LEFT shot (-52, -14, 0) (0.84 s), hold until match time SHOOT_AT_S (7.0 s) so the
        // partner can tip the RIGHT CELL and bring the LEFT CELL up, shoot the preload at the LEFT CELL, then park
        // in one spline (1.83 s, same as Biobuzz_2_Tip_Auto's park) on the LEFT side of the LOADING ZONE facing
        // forward: (-49.5, -58, 90). Parked ~11.3 s. 2.5 in clear of a preload-auto partner parked at (-32, -61, 90).
        double leftShotArriveS = 0.84;
        double leftShootAtS = 7.0;
        leftPreloadBot.runAction(leftPreloadBot.getDrive().actionBuilder(new Pose2d(-65, -11, Math.toRadians(0)))
                    .setTangent(Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(-52, -14), Math.toRadians(-75), maxVel, maxAccel)
                    .waitSeconds(leftShootAtS - leftShotArriveS)   // hold for the partner's tip
                    .waitSeconds(VOLLEY_S)                         // preload volley, LEFT CELL
                    .setTangent(Math.toRadians(-86.75))
                .splineToSplineHeading(new Pose2d(-49.5, -58, Math.toRadians(90)), Math.toRadians(-86.75), maxVel, maxAccel)
                .build());

        // 2 TIP AUTO (cyan) - exactly Biobuzz_2_Tip_Auto (no camera, shooter facing forward): the TIPPED plan of
        // the HIVE auto - preload RIGHT, wall set to the angled LEFT shot, FLOWER 1 shot at (-52, -14), FLOWER 2
        // (only if the time budget allows) shot at the angled LEFT pose, then park.
        Pose2d leftNear2t = new Pose2d(-55.46, -40.00, Math.toRadians(25.0));
        Pose2d flowerOne2t = new Pose2d(-55, -22, Math.toRadians(180));
        Pose2d flowerTwo2t = new Pose2d(24, -55, Math.toRadians(-90));
        TrajectoryActionBuilder twoTipAuto = twoTipAutoBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S)   // preload: spin-up + one cycle, RIGHT CELL
                    .setTangent(Math.toRadians(-135))   // turn to face down, then straight down x = 61 into the GARDEN
                .splineToSplineHeading(new Pose2d(60, -36, Math.toRadians(270)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -48), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -61), Math.toRadians(-90), gardenVel, maxAccel)
                    .waitSeconds(0.25)  // WALL_SET_DWELL_S
                    .setTangent(Math.toRadians(135))
                .splineToSplineHeading(new Pose2d(30, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-33, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(leftNear2t, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // wall-set volley, LEFT CELL
                    .setTangent(tangentToStaging(leftNear2t, flowerOne2t));
        twoTipAuto = approachFlower(twoTipAuto, flowerOne2t, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME);  // collectFromFlower, from arrival
        twoTipAuto = departFlower(twoTipAuto, flowerOne2t, maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-52, -14, Math.toRadians(1)), Math.toRadians(155), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // FLOWER 1 volley, LEFT CELL
                    .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(0, -41, Math.toRadians(-15)), Math.toRadians(-15), maxVel, maxAccel);
        twoTipAuto = approachFlower(twoTipAuto, flowerTwo2t, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)   // collectFromFlower
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(24, -47), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(6, -42, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-30, -40, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(leftNear2t, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // FLOWER 2 volley, LEFT CELL (skipped on the robot if out of time)
                    .setTangent(Math.toRadians(-60))    // parkFromNear (1.10 s)
                .splineToSplineHeading(new Pose2d(-49.50, -58.00, Math.toRadians(90.00)), Math.toRadians(-90), maxVel, maxAccel);
        twoTipAutoBot.runAction(twoTipAuto.build());

        // TURRET 2 TIP - exactly Biobuzz_2_Tip_TurretAuto, turret travel +-90 (TurretConstants.TURRET_LIMIT_DEG), every
        // shot within +-80. Same start facing the HIVE, same preload-tip decision and CELL order as the 2-tip HIVE auto,
        // GARDEN from the top. Shots (all from proven distances): LEFT at (-55.46, -40) facing 0 (turret +25) after the
        // wall set and FLOWER 2; tipped FLOWER 1 at (-52, -14) facing -20 (turret +13, the fixed autos' 41.3 in shot);
        // not-tipped FLOWER 1 at (-55.46, -40) facing 100 (turret -75); RIGHT wall set facing 235 (turret -80).
        // Simulated park (cycleShootingTime 1.0): ~26.8 s tipped (+ tip time), ~27.2 s not tipped, every set.
        Pose2d tLeft = new Pose2d(-55.46, -40.00, Math.toRadians(0));
        Pose2d tLeftHigh = new Pose2d(-55.46, -40.00, Math.toRadians(100));
        Pose2d tF1Shot = new Pose2d(-52, -14, Math.toRadians(-20));
        Pose2d tRight = new Pose2d(56.69, -40.01, Math.toRadians(235));
        Pose2d tFlowerOne = new Pose2d(-55, -22, Math.toRadians(180));
        Pose2d tFlowerTwo = new Pose2d(24, -55, Math.toRadians(-90));
        Vector2d tPark = new Vector2d(-49.5, -58);

        TrajectoryActionBuilder turretTip = turretTipBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S + TIP_SEEN_AFTER_PRELOAD_S)   // preload RIGHT, tip start seen
                    .setTangent(Math.toRadians(-135))   // turn to face down, then straight down x = 61 into the GARDEN
                .splineToSplineHeading(new Pose2d(60, -36, Math.toRadians(270)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -48), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -61), Math.toRadians(-90), gardenVel, maxAccel)
                    .waitSeconds(0.25)  // WALL_SET_DWELL_S
                    .setTangent(Math.toRadians(135))
                .splineToSplineHeading(new Pose2d(30, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToLinearHeading(new Pose2d(-33, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(tLeft.position, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // wall-set volley, LEFT CELL (turret +25)
                    .setTangent(tangentToStaging(tLeft, tFlowerOne));
        turretTip = approachFlower(turretTip, tFlowerOne, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME);
        turretTip = departFlower(turretTip, tFlowerOne, maxVel, maxAccel)
                .splineToSplineHeading(tF1Shot, Math.toRadians(120), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // FLOWER 1 volley, LEFT CELL (turret +13)
                    .setTangent(Math.toRadians(-60))
                .splineToLinearHeading(new Pose2d(0, -42, Math.toRadians(-15)), Math.toRadians(-15), maxVel, maxAccel);
        turretTip = approachFlower(turretTip, tFlowerTwo, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(24, -47), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(6, -42, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-30, -40, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(tLeft, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // FLOWER 2 assurance volley, LEFT CELL (turret +25)
                .strafeToConstantHeading(tPark, maxVel, maxAccel);
        turretTipBot.runAction(turretTip.build());

        TrajectoryActionBuilder turretNoTip = turretNoTipBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S + TIP_START_WAIT_S)   // preload RIGHT, no tip in the wait
                    .setTangent(Math.toRadians(-135))   // turn to face down, then straight down x = 61 into the GARDEN
                .splineToSplineHeading(new Pose2d(60, -36, Math.toRadians(270)), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -48), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(61, -61), Math.toRadians(-90), gardenVel, maxAccel)
                    .waitSeconds(0.25)  // WALL_SET_DWELL_S
                    .setTangent(Math.toRadians(90))
                .splineToSplineHeading(tRight, Math.toRadians(120), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // wall-set volley, RIGHT CELL (turret -80)
                    .setTangent(tangentToStaging(tRight, tFlowerTwo));
        turretNoTip = approachFlower(turretNoTip, tFlowerTwo, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(24, -47), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(6, -42, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(-30, -40, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(tLeft, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // FLOWER 2 volley, LEFT CELL (turret +25)
                    .setTangent(tangentToStaging(tLeft, tFlowerOne));
        turretNoTip = approachFlower(turretNoTip, tFlowerOne, maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME);
        turretNoTip = departFlower(turretNoTip, tFlowerOne, maxVel, maxAccel)
                .splineToSplineHeading(tLeftHigh, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // FLOWER 1 volley, LEFT CELL (turret -75)
                .strafeToConstantHeading(tPark, maxVel, maxAccel);
        turretNoTipBot.runAction(turretNoTip.build());

        // FLOWER-FIRST 2 TIP (pink) - exactly Biobuzz_2_Tip_FlowerFirst_Auto, with the poses of the current
        // Biobuzz_2_Tip_Auto. Every leg is prebuilt on the robot too, so this is the exact path.
        VelConstraint ffGardenVel = new MinVelConstraint(Arrays.asList(
                (VelConstraint) (robotPose, _path, _disp) -> robotPose.position.x.value() > 50.0 && robotPose.position.y.value() < -48 ? 8 : 60, maxVel));
        Pose2d ffLeftNear = new Pose2d(-59.5, -35.0, Math.toRadians(25.0));
        Pose2d ffLeftShot = new Pose2d(-52, -14, Math.toRadians(0));
        Pose2d ffFlowerOne = new Pose2d(-56, -26.1, Math.toRadians(180));
        Pose2d ffFlowerTwo = new Pose2d(22, -52, Math.toRadians(-90));
        double ffFlowerTwoApproachIn = 10.0;   // Biobuzz_2_Tip_FlowerFirst_Auto.FLOWER_TWO_APPROACH_IN
        Pose2d ffPark = new Pose2d(-49.5, -58, Math.toRadians(90));
        Vector2d ffGardenEnd = new Vector2d(63, -65);
        double ffWallDwell = 0.40;   // WALL_SET_DWELL_S
        TrajectoryActionBuilder flowerFirst = flowerFirstBot.getDrive().actionBuilder(new Pose2d(61, -14, Math.toRadians(180)))
                    .waitSeconds(PRELOAD_SPINUP_S + VOLLEY_S)   // preload: up to 4 s spin-up, then the volley
                    .setTangent(Math.toRadians(180))            // forward arc, heading follows the path
                .splineToSplineHeading(new Pose2d(28, -40, Math.toRadians(-90)), Math.toRadians(-170), maxVel, maxAccel)
                .splineToConstantHeading(new Vector2d(ffFlowerTwo.position.x, ffFlowerTwo.position.y + ffFlowerTwoApproachIn), Math.toRadians(-90), maxVel, maxAccel)
                .splineToConstantHeading(ffFlowerTwo.position, Math.toRadians(-90), maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME)   // bottom FLOWER
                    .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(ffFlowerTwo.position.x, ffFlowerTwo.position.y + FLOWER_RAMP_CLEAR_IN), Math.toRadians(90), maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(10, -46, Math.toRadians(0)), Math.toRadians(180), maxVel, maxAccel)
                .splineToSplineHeading(ffLeftNear, Math.toRadians(165), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S)   // bottom FLOWER volley at leftNear
                    .setTangent(Math.toRadians(20))
                .splineToSplineHeading(flowerStaging(ffFlowerOne), Math.toRadians(180), maxVel, maxAccel)
                .splineToConstantHeading(ffFlowerOne.position, Math.toRadians(180), maxVel, maxAccel)
                    .waitSeconds(FLOWER_COLLECT_TIME);
        flowerFirst = departFlower(flowerFirst, ffFlowerOne, maxVel, maxAccel)
                .splineToSplineHeading(new Pose2d(ffLeftShot.position.x + 1, ffLeftShot.position.y - 3, ffLeftShot.heading.toDouble()), Math.toRadians(120), maxVel, maxAccel)
                .splineToConstantHeading(ffLeftShot.position, Math.toRadians(120), maxVel, maxAccel)
                    .waitSeconds(VOLLEY_S);   // FLOWER 1 volley at (-52,-14)
        if (FLOWER_FIRST_WALL_SET == 0) {
            flowerFirst = flowerFirst.setTangent(Math.toRadians(-90))   // parkFromShot
                    .splineToSplineHeading(ffPark, Math.toRadians(-90), maxVel, maxAccel);
        } else {
            flowerFirst = flowerFirst.setTangent(Math.toRadians(-60))
                    .splineToSplineHeading(new Pose2d(-33, -40, Math.toRadians(0)), Math.toRadians(0), maxVel, maxAccel)
                    .splineToConstantHeading(new Vector2d(30, -40), Math.toRadians(0), maxVel, maxAccel)
                    .splineToSplineHeading(new Pose2d(56, -34, Math.toRadians(285)), Math.toRadians(-45), maxVel, maxAccel)
                    .splineToConstantHeading(new Vector2d(63, -41.5), Math.toRadians(-90), maxVel, maxAccel)
                    .splineToConstantHeading(ffGardenEnd, Math.toRadians(-90), ffGardenVel, maxAccel)
                    .waitSeconds(ffWallDwell)
                    .setTangent(Math.toRadians(135))
                    .splineToSplineHeading(new Pose2d(30, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel);
            if (FLOWER_FIRST_WALL_SET == 2) {
                flowerFirst = flowerFirst
                        .splineToLinearHeading(new Pose2d(-33, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                        .splineToSplineHeading(ffLeftNear, Math.toRadians(180), maxVel, maxAccel)
                        .waitSeconds(VOLLEY_S)   // wall-set volley at leftNear
                        .setTangent(Math.toRadians(-60))   // parkFromNear
                        .splineToSplineHeading(ffPark, Math.toRadians(-90), maxVel, maxAccel);
            } else {
                flowerFirst = flowerFirst
                        .splineToLinearHeading(new Pose2d(-38, -40, Math.toRadians(360)), Math.toRadians(180), maxVel, maxAccel)
                        .splineToSplineHeading(new Pose2d(-49.5, -50, Math.toRadians(90)), Math.toRadians(-90), maxVel, maxAccel)
                        .splineToConstantHeading(ffPark.position, Math.toRadians(-90), maxVel, maxAccel);
            }
        }
        flowerFirstBot.runAction(flowerFirst.build());

        // Biobuzz_2_Tip_Enhanced_Auto, leg by leg as the auto builds them (keep in sync).
        {
            double ia = 270 + ENHANCED_INTAKE_ANGLE_DEG;
            Pose2d eBegin = new Pose2d(72 - 7.5, ENHANCED_START_Y, Math.toRadians(270));
            Pose2d eGardenEnd = new Pose2d(62, -60.8, Math.toRadians(ia));
            Vector2d eShakeSide = new Vector2d(eGardenEnd.position.x + ENHANCED_SHAKE_STRAFE_IN * Math.cos(Math.toRadians(ia - 90)),
                    eGardenEnd.position.y + ENHANCED_SHAKE_STRAFE_IN * Math.sin(Math.toRadians(ia - 90)));
            Vector2d eShakeBack = new Vector2d(eShakeSide.x + ENHANCED_SHAKE_IN * Math.cos(Math.toRadians(ia + 180)),
                    eShakeSide.y + ENHANCED_SHAKE_IN * Math.sin(Math.toRadians(ia + 180)));
            Pose2d eFlowerOne = new Pose2d(-57, -26.1, Math.toRadians(180));
            Pose2d eStaging = flowerStaging(eFlowerOne);
            Pose2d eFlowerTwo = new Pose2d(22, -57, Math.toRadians(-90));
            Pose2d eFlowerTwoStaging = enhancedApproach(eFlowerTwo, -90, 10);
            Vector2d eFlowerOneOut = new Vector2d(-47, -26.1), eFlowerTwoOut = new Vector2d(22, -49);
            Pose2d ePark = new Pose2d(-51, -58, Math.toRadians(270));
            VelConstraint eVel = enhancedVel();
            AccelConstraint eAccel = new ProfileAccelConstraint(-1000, 1000);
            VelConstraint eGardenVel = enhancedSlowZone(p -> p.position.x > 50 && p.position.y < -48, ENHANCED_GARDEN_VEL);
            VelConstraint eFlowerOneVel = enhancedSlowZone(p -> Math.hypot(p.position.x - eFlowerOne.position.x, p.position.y - eFlowerOne.position.y) < 5, 18);
            VelConstraint eFlowerTwoVel = enhancedSlowZone(p -> Math.hypot(p.position.x - eFlowerTwo.position.x, p.position.y - eFlowerTwo.position.y) < 5, 18);

            java.util.List<Action> e = new java.util.ArrayList<>();
            e.add(new SleepAction(PRELOAD_SPINUP_S + CYCLE_SHOOTING_TIME));   // preload volley (gate opens during the spin-up), RIGHT CELL
            TrajectoryActionBuilder wall = enhancedBuilder(eBegin)
                    .setTangent(Math.toRadians(270))   // startToGarden: straight down the wall, no sideways movement,
                    .splineToConstantHeading(new Vector2d(eBegin.position.x, -52), Math.toRadians(270), eGardenVel, eAccel)
                    .splineToSplineHeading(eGardenEnd, Math.toRadians(255), eGardenVel, eAccel)   // then swing the nose 10 deg in, back swinging off the wall
                    .strafeTo(eShakeSide);   // shake: a little to the robot's right, then short back / forth, ending back
            for (int i = 0; i < (ENHANCED_SHAKE_MOVES | 1); i++) wall = wall.strafeTo(i % 2 == 0 ? eShakeBack : eShakeSide);
            e.add(wall.build());
            e.add(enhancedChainAction(enhancedChain(new Pose2d(eShakeBack, Math.toRadians(ia)))   // gardenToStaging
                    .then(enhancedPath(new Pose2d(eShakeBack, Math.toRadians(166)), b -> b.setTangent(Math.toRadians(166))
                            .splineTo(new Vector2d(13.2, -46.9), Math.toRadians(166), eVel, eAccel)
                            .splineTo(eStaging.position, Math.toRadians(149), eVel, eAccel)), null)
                    .endHeading(Math.toRadians(180)).build()));
            e.add(new SleepAction(ENHANCED_CONVERGE_S + CYCLE_SHOOTING_TIME));   // wall-set volley (gate opened on arrival); feed keeps running
            e.add(enhancedBuilder(eStaging).setTangent(Math.toRadians(180))   // stagingToFlowerOne (ramp lowers on the way)
                    .splineToConstantHeading(eFlowerOne.position, Math.toRadians(180), eFlowerOneVel, eAccel).build());
            e.add(new SleepAction(ENHANCED_FLOWER_ONE_SHOOT_S));   // ramp down, still shooting: intake + shoot at FLOWER 1, then gate closes
            if (ENHANCED_F2 == 0) {
                e.add(enhancedChainAction(enhancedChain(eFlowerOne)   // flowerOneToPark
                        .then(enhancedPath(eFlowerOne, b -> b.setReversed(true).splineTo(eFlowerOneOut, Math.toRadians(0), eVel, eAccel)), null, 2)
                        .then(enhancedPath(new Pose2d(eFlowerOneOut, Math.toRadians(-90)), b -> b.setTangent(Math.toRadians(-90))
                                .splineTo(ePark.position, Math.toRadians(-90), eVel, eAccel)), null)
                        .build()));
            } else {
                e.add(enhancedChainAction(enhancedChain(eFlowerOne)   // flowerOneToFlowerTwo: one continuous move - 8 in straight
                        .then(enhancedPath(eFlowerOne, b -> b.setTangent(Math.toRadians(0))   // back (ramp clear), curve down to an exact
                                .splineToConstantHeading(new Vector2d(-49, -26.1), Math.toRadians(0), eVel, eAccel)   // straight past the
                                .splineToSplineHeading(new Pose2d(-17.5, -40, Math.toRadians(170)), Math.toRadians(0), eVel, eAccel)   // HIVE at y -40
                                .splineToSplineHeading(new Pose2d(6, -40, Math.toRadians(196)), Math.toRadians(0), eVel, eAccel)   // turning on the
                                .splineToSplineHeading(eFlowerTwoStaging, Math.toRadians(-90), eVel, eAccel)   // way, curve down into
                                .splineToConstantHeading(eFlowerTwo.position, Math.toRadians(-90), eFlowerTwoVel, eAccel)), null)   // FLOWER 2
                        .build()));
                e.add(new SleepAction(FLOWER_COLLECT_TIME));   // collect (no shot at the FLOWER: no line into the up CELL from there)
                if (ENHANCED_F2 == 2) {
                    Vector2d eShotRunStart = new Vector2d(-2, -37.5), eShotRunEnd = new Vector2d(-29, -37);
                    double eShotRunDir = Math.atan2(eShotRunEnd.y - eShotRunStart.y, eShotRunEnd.x - eShotRunStart.x);
                    Pose2d eFlowerTwoShot = new Pose2d(-54, -38, Math.toRadians(9));
                    e.add(enhancedChainAction(enhancedChain(eFlowerTwo)   // flowerTwoToShot: straight back until the ramp is clear,
                            .then(enhancedPath(eFlowerTwo, b -> b.setReversed(true)   // backward arc, exact straight past the HIVE
                                    .splineTo(eFlowerTwoOut, Math.toRadians(90), eVel, eAccel)   // (4.7 in clear, 2 in higher than before so
                                    .splineTo(eShotRunStart, eShotRunDir, eVel, eAccel)   // farther from the partner), then up-left to
                                    .splineTo(eShotRunEnd, eShotRunDir, eVel, eAccel)   // the shot, SOFT stop
                                    .splineTo(eFlowerTwoShot.position, Math.toRadians(189), eVel, eAccel)), null)
                            .build()));
                    e.add(new SleepAction(ENHANCED_CONVERGE_S + CYCLE_SHOOTING_TIME));   // assurance volley at the rear (LEFT) CELL, ~45 in, gate pre-opened
                    e.add(enhancedChainAction(enhancedChain(eFlowerTwoShot)   // flowerTwoShotToPark: curve down the LEFT side of the
                            .then(enhancedPath(eFlowerTwoShot, b -> b.setTangent(Math.toRadians(-115))   // LOADING ZONE (turning to 80 deg,
                                    .splineToSplineHeading(new Pose2d(-56.5, -54, Math.toRadians(80)), Math.toRadians(-30), eVel, eAccel)   // ~1 in
                                    .splineToConstantHeading(new Vector2d(-49.5, -54), Math.toRadians(0), eVel, eAccel)), null)   // clear of
                            .build()));   // the partner), then strafe right at ~23 in/s: the side pushes the partner ~6 in
                } else {
                    e.add(enhancedChainAction(enhancedChain(eFlowerTwo)   // flowerTwoToPark (intake only, no stop)
                            .then(enhancedPath(eFlowerTwo, b -> b.setReversed(true)
                                    .splineTo(eFlowerTwoOut, Math.toRadians(90), eVel, eAccel)
                                    .splineTo(new Vector2d(1, -39), Math.toRadians(180), eVel, eAccel)
                                    .splineTo(new Vector2d(-40, -39), Math.toRadians(180), eVel, eAccel)
                                    .splineTo(ePark.position, Math.toRadians(-90), eVel, eAccel)), null)
                            .build()));
                }
            }
            enhancedBot.runAction(new SequentialAction(e));
        }

        // Load the 2026-27 BioBuzz field image from disk.
        // >>> Change this path to wherever you saved the BioBuzz field PNG. <<<
        //   Windows: "C:\\Users\\YourName\\Documents\\biobuzz_field.png"
        //   Mac:     "/Users/YourName/Documents/biobuzz_field.png"
        Image biobuzzField = null;
        try {
            biobuzzField = ImageIO.read(new File("C:\\Users\\nikmu\\Downloads\\biobuzz_field.png"));
        } catch (IOException e) {
            e.printStackTrace();
        }

        meepMeep.setBackground(biobuzzField)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f);
        if (SHOW_OLD_PATHS) meepMeep.addEntity(sampleBot2).addEntity(sampleBot);
        if (SHOW_HIVE_AUTOS) meepMeep.addEntity(threeTipNewBot).addEntity(twoTipNewBot);
        if (SHOW_2TIP_HIVE_BRANCHES && !SHOW_HIVE_AUTOS) meepMeep.addEntity(twoTipNewBot);
        if (SHOW_2TIP_HIVE_BRANCHES) meepMeep.addEntity(twoTipNoTipBot);
        if (SHOW_2TIP_AUTO) meepMeep.addEntity(twoTipAutoBot);
        if (SHOW_TURRET_2TIP) meepMeep.addEntity(turretTipBot).addEntity(turretNoTipBot);
        if (SHOW_FLOWER_FIRST) meepMeep.addEntity(flowerFirstBot);
        if (SHOW_PRELOAD_AUTO) meepMeep.addEntity(preloadBot);
        if (SHOW_PARK_AUTO) meepMeep.addEntity(parkBot);
        if (SHOW_LEFT_PRELOAD_AUTO) meepMeep.addEntity(leftPreloadBot);
        if (SHOW_ENHANCED_2TIP) meepMeep.addEntity(enhancedBot);
        meepMeep.start();
    }
}
