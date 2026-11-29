package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.BiobuzzRobotConstants;

/**
 * The FLOWER ramp, driven by TWO servos, one on each side of the robot, each linked to the ramp by
 * its own bar. The servos are mounted mirror-image, so to move the ramp one turns clockwise while the
 * other turns counter-clockwise by the SAME angle: a 1 : -1 ratio. In servo positions (0..1 over
 * the same range, same servo model) that is {@code right = 1 - left}.
 *
 * Callers keep using one "ramp position", which is the LEFT servo's position
 * (BiobuzzRobotConstants.flowerRampStowedPos / flowerRampIntakePos, same numbers as the old single
 * servo). The RIGHT servo is mapped linearly between its own two endpoints:
 *     f     = (pos - leftStowed) / (leftIntake - leftStowed)       0 = stowed, 1 = intake
 *     right = rightStowed + f * (rightIntake - rightStowed)
 * With the defaults rightStowed = 1 - leftStowed and rightIntake = 1 - leftIntake that is exactly
 * {@code right = 1 - left}. If the splines / horns don't line up perfectly (they never quite do) the
 * ramp twists: trim flowerRampRightStowedPos / flowerRampRightIntakePos on the dashboard until both
 * bars sit evenly at both ends - the mapping then also keeps every position in between matched.
 *
 * If only one servo is in the configuration the ramp still moves with that one (and status() says
 * so); the constructor throws only when neither is configured, like hardwareMap.get did before.
 */
public class FlowerRamp {
    private final Servo left, right;
    private String fault = "";
    private double lastLeft = Double.NaN, lastRight = Double.NaN;
    private double position = Double.NaN;

    public FlowerRamp(HardwareMap hardwareMap) {
        Servo l = null, r = null;
        try {
            l = hardwareMap.get(Servo.class, BiobuzzRobotConstants.flowerRampLeft);
        } catch (Exception e) {
            fault += "'" + BiobuzzRobotConstants.flowerRampLeft + "' missing ";
        }
        try {
            r = hardwareMap.get(Servo.class, BiobuzzRobotConstants.flowerRampRight);
        } catch (Exception e) {
            fault += "'" + BiobuzzRobotConstants.flowerRampRight + "' missing ";
        }
        if (l == null && r == null) {
            throw new IllegalArgumentException("flower ramp servos '" + BiobuzzRobotConstants.flowerRampLeft
                    + "' and '" + BiobuzzRobotConstants.flowerRampRight + "' not in the configuration");
        }
        left = l;
        right = r;
    }

    /** Right servo position for a ramp (= left servo) position. */
    public static double rightFor(double leftPos) {
        double ls = BiobuzzRobotConstants.flowerRampStowedPos, li = BiobuzzRobotConstants.flowerRampIntakePos;
        double rs = BiobuzzRobotConstants.flowerRampRightStowedPos, ri = BiobuzzRobotConstants.flowerRampRightIntakePos;
        if (Math.abs(li - ls) < 1e-6) return Range.clip(1.0 - leftPos, 0.0, 1.0);   // endpoints equal: plain mirror
        double f = (leftPos - ls) / (li - ls);
        return Range.clip(rs + f * (ri - rs), 0.0, 1.0);
    }

    /** Move the ramp; {@code pos} is in LEFT-servo units (flowerRampStowedPos / flowerRampIntakePos). */
    public void setPosition(double pos) {
        position = pos;
        double l = Range.clip(pos, 0.0, 1.0), r = rightFor(pos);
        if (left != null && l != lastLeft) {
            left.setPosition(l);
            lastLeft = l;
        }
        if (right != null && r != lastRight) {
            right.setPosition(r);
            lastRight = r;
        }
    }

    public void stow() { setPosition(BiobuzzRobotConstants.flowerRampStowedPos); }
    public void lower() { setPosition(BiobuzzRobotConstants.flowerRampIntakePos); }

    public double getPosition() { return position; }

    public boolean bothConfigured() { return left != null && right != null; }

    /** e.g. "L 0.65 / R 0.35" plus a warning when one side is missing. */
    public String status() {
        return String.format("L %.2f / R %.2f", lastLeft, lastRight)
                + (bothConfigured() ? "" : "  ONE SERVO ONLY: " + fault.trim());
    }
}
