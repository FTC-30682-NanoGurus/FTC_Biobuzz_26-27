package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * goBILDA RGB Indicator Light(s) on a SERVO port.
 *
 * The light reads a servo PWM signal and turns the pulse width into a color, so the SDK drives it
 * as an ordinary Servo and setPosition() picks the color instead of an angle. The two lights are
 * daisy chained off one port, which means ONE Servo object and one setPosition() call drives both
 * and they always show the same color. Configure the port as type "Servo" named
 * BiobuzzRobotConstants.indicatorLight.
 *
 * THE COLOR POSITIONS BELOW ARE UNVERIFIED. goBILDA only publishes the pulse-width-to-color chart
 * as an image (Product Insight #4 on the product page), and the values here are the ones that
 * circulate in the FTC community, interpreted as servo positions on the Hub's default PWM range.
 * Run BeamBreakLightTest in JOG mode, step the position until each color is right, and write the
 * real numbers in here - or edit them live over FtcDashboard, since they are @Config.
 *
 * Deliberately NOT calling ServoImplEx.setPwmRange(): the chart's numbers assume the default range,
 * so widening the range to the light's full 500-2500us spec would shift every color.
 *
 * {@link #update()} must be called once per loop - that is what writes to the hub and what makes
 * {@link #flash} advance.
 */
@Config
public class IndicatorLight {
    public enum Color { OFF, RED, ORANGE, YELLOW, SAGE, GREEN, AZURE, BLUE, INDIGO, VIOLET, WHITE }

    // Servo positions per color - see the warning above, these need checking on the real light.
    public static double
            OFF_POS = 0.0,
            RED_POS = 0.279,
            ORANGE_POS = 0.333,
            YELLOW_POS = 0.388,
            SAGE_POS = 0.444,
            GREEN_POS = 0.500,
            AZURE_POS = 0.555,
            BLUE_POS = 0.611,
            INDIGO_POS = 0.666,
            VIOLET_POS = 0.722,
            WHITE_POS = 0.777;

    private final String name;
    private final Telemetry telemetry;
    private final Servo light;

    private Color steady = Color.OFF;
    private Double manualPos = null;  // set by setRawPosition(), for calibration

    private Color flashColor = null;  // null when not flashing
    private double flashOnSec = 0.1, flashOffSec = 0.1;
    private int flashesLeft = 0;      // -1 means flash until told otherwise
    private boolean flashOn = false;
    private final ElapsedTime phase = new ElapsedTime();

    private double lastWritten = Double.NaN;

    public IndicatorLight(HardwareMap hardwareMap, Telemetry telemetry, String name) {
        this.telemetry = telemetry;
        this.name = name;
        light = hardwareMap.tryGet(Servo.class, name);
    }

    /** Hold one color until told otherwise. Cancels any flash in progress. */
    public void setColor(Color color) {
        steady = color;
        flashColor = null;
        manualPos = null;
    }

    public void off() {
        setColor(Color.OFF);
    }

    /** Flash a color {@code count} times, then fall back to whatever steady color was last set. */
    public void flash(Color color, double onSec, double offSec, int count) {
        flashColor = color;
        flashOnSec = onSec;
        flashOffSec = offSec;
        flashesLeft = count <= 0 ? -1 : count;
        flashOn = true;
        manualPos = null;
        phase.reset();
    }

    public void flash(Color color) {
        flash(color, 0.1, 0.1, 3);
    }

    public void flash(Color color, int count) {
        flash(color, 0.1, 0.1, count);
    }

    public boolean isFlashing() {
        return flashColor != null;
    }

    /** Write a position straight through, for finding the real color values. Cancels any flash. */
    public void setRawPosition(double position) {
        manualPos = Range.clip(position, 0.0, 1.0);
        flashColor = null;
    }

    public void update() {
        if (flashColor != null && phase.seconds() >= (flashOn ? flashOnSec : flashOffSec)) {
            phase.reset();
            if (flashOn) {                              // an ON phase just ended = one flash done
                if (flashesLeft > 0) flashesLeft--;
                if (flashesLeft == 0) flashColor = null;
                flashOn = false;
            } else {
                flashOn = true;
            }
        }

        double target;
        if (manualPos != null) {
            target = manualPos;
        } else if (flashColor != null) {
            target = positionOf(flashOn ? flashColor : Color.OFF);
        } else {
            target = positionOf(steady);
        }

        // Only write when it actually changes - no point re-sending the same PWM every loop.
        if (Double.isNaN(lastWritten) || Math.abs(target - lastWritten) > 1e-6) {
            lastWritten = target;
            if (light != null) light.setPosition(target);
        }
    }

    public static double positionOf(Color color) {
        switch (color) {
            case RED:    return RED_POS;
            case ORANGE: return ORANGE_POS;
            case YELLOW: return YELLOW_POS;
            case SAGE:   return SAGE_POS;
            case GREEN:  return GREEN_POS;
            case AZURE:  return AZURE_POS;
            case BLUE:   return BLUE_POS;
            case INDIGO: return INDIGO_POS;
            case VIOLET: return VIOLET_POS;
            case WHITE:  return WHITE_POS;
            case OFF:
            default:     return OFF_POS;
        }
    }

    public boolean isConnected() {
        return light != null;
    }

    public double getPosition() {
        return lastWritten;
    }

    public void telemetry() {
        if (light == null) {
            telemetry.addData(name, "MISSING - configure \"" + name
                    + "\" as a Servo on a servo port");
            return;
        }
        String shown = manualPos != null ? "manual"
                : flashColor != null ? "flashing " + flashColor
                : steady.toString();
        telemetry.addData(name, shown);
        telemetry.addData("  " + name + " pos", "%.3f", lastWritten);
    }
}
