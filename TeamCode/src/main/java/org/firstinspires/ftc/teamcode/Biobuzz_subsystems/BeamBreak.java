package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * One Adafruit IR break beam (2167 / 2168) read as a digital input.
 *
 * WIRING / POLARITY: the Adafruit receiver's signal is open collector, so it only ever pulls the
 * line LOW - something has to pull it back up. The Control Hub's digital inputs have an internal
 * pull-up, and the schematic also puts a 10k from the receiver's white wire to its red wire, so
 * either way the line idles HIGH. Beam intact = HIGH, beam broken = LOW. That is why
 * {@link #readRaw()} inverts getState(), the same way DECODE_subsystems/Intake.java reads
 * magnet_sensor. If the real light ends up reading backwards, flip {@link #INVERTED} rather than
 * editing the logic.
 *
 * Configure the receiver on a DIGITAL port in the robot config as type "Digital Device". Only the
 * receiver goes to the Hub - the emitter just needs power and ground.
 *
 * DEBOUNCE: the edge of a game piece crossing the beam makes the line chatter, which would count
 * one piece as several trips. A reading has to hold steady before it is accepted, and the two
 * directions get their own windows because they want opposite things:
 *
 *   {@link #BREAK_DEBOUNCE_SEC}  rejects chatter on the way in. Too short and one piece counts
 *                                twice; this is the one to RAISE for double counting.
 *   {@link #CLEAR_DEBOUNCE_SEC}  how long the beam must read clear before the clear is believed.
 *                                Pure latency - nothing is gained by being slow to notice the beam
 *                                came back, so this is the one to LOWER for faster recovery.
 *
 * REFRACTORY: {@link #REFRACTORY_SEC} is the floor on the time between two COUNTED breaks. It is
 * what lets the clear window go short without double counting, because a mid-piece gap can then be
 * believed instantly without the bounce that follows it counting as a second piece. Off by default.
 *
 * It filters the COUNT, not the STATE: {@link #isBroken()} always tracks what the beam is actually
 * doing, so a suppressed break still shows as BROKEN - only {@link #justBroke()} and
 * {@link #getTripCount()} skip it, and {@link #getSuppressedCount()} says how often that happened.
 * {@link #justCleared()} is never suppressed, so a bounce that was counted once reads as one long
 * break rather than two short ones.
 *
 * TUNING, with BeamBreakCounterTeleOp's telemetry: break once and read "Closest gap" - that is the
 * length of the false clear inside one piece. Set REFRACTORY_SEC above it, but below the smallest
 * real gap between two separate pieces. If the false gap is the LONGER of the two, no timing value
 * can separate them and the beam has to be moved.
 *
 * {@link #update()} must be called once per loop, before anything reads the state.
 */
@Config
public class BeamBreak {
    /** How long a raw BROKEN reading must hold before it counts. Raise if one piece counts twice. */
    public static double BREAK_DEBOUNCE_SEC = 0.008;

    /** How long a raw CLEAR reading must hold before it counts. Lower for faster recovery. */
    public static double CLEAR_DEBOUNCE_SEC = 0.001;

    /**
     * Minimum time between two COUNTED breaks. A break accepted sooner than this after the last
     * counted one still sets the state, but is not counted and does not fire justBroke().
     * 0 disables it, which is the behavior this class had before the field existed.
     */
    public static double REFRACTORY_SEC = 0.0;

    /** Flip only if the sensor reads broken when the beam is clear (wiring opposite to the above). */
    public static boolean INVERTED = false;

    private final String name;
    private final Telemetry telemetry;
    private final DigitalChannel channel;
    private final ElapsedTime sinceRawChange = new ElapsedTime();
    private final ElapsedTime sinceCountedBreak = new ElapsedTime();

    private boolean broken = false;     // accepted, debounced state
    private boolean rawPending = false; // most recent raw reading, still waiting out the debounce
    private boolean justBroke = false;
    private boolean justCleared = false;
    private int tripCount = 0;
    private int suppressedCount = 0;
    private boolean countedAny = false; // until the first count there is nothing to be too soon after

    public BeamBreak(HardwareMap hardwareMap, Telemetry telemetry, String name) {
        this.telemetry = telemetry;
        this.name = name;

        // tryGet so a tuning opmode still runs on a partly wired robot, like ColorSensorTest does.
        channel = hardwareMap.tryGet(DigitalChannel.class, name);
        if (channel != null) {
            channel.setMode(DigitalChannel.Mode.INPUT);
            broken = readRaw();
            rawPending = broken;
        }
        sinceRawChange.reset();
    }

    private boolean readRaw() {
        boolean low = !channel.getState(); // LOW means the beam is broken
        return INVERTED != low;            // XOR: INVERTED flips the meaning
    }

    public void update() {
        justBroke = false;
        justCleared = false;
        if (channel == null) return;

        boolean raw = readRaw();

        if (raw != rawPending) {    // reading moved - restart the debounce window
            rawPending = raw;
            sinceRawChange.reset();
            return;
        }
        // raw == true means broken, so this picks the window for the direction being accepted.
        double window = raw ? BREAK_DEBOUNCE_SEC : CLEAR_DEBOUNCE_SEC;

        if (raw != broken && sinceRawChange.seconds() >= window) {
            broken = raw;                   // the state is always the truth, counted or not
            if (broken) {
                boolean tooSoon = countedAny && REFRACTORY_SEC > 0
                        && sinceCountedBreak.seconds() < REFRACTORY_SEC;
                if (tooSoon) {
                    suppressedCount++;      // same piece bouncing, not a new one
                } else {
                    justBroke = true;
                    tripCount++;
                    countedAny = true;
                    sinceCountedBreak.reset();
                }
            } else {
                justCleared = true;
            }
        }
    }

    /** True for as long as something sits in the beam. */
    public boolean isBroken() {
        return broken;
    }

    /** True only on the loop where the beam went clear -> broken. One game piece, one event. */
    public boolean justBroke() {
        return justBroke;
    }

    /** True only on the loop where the beam went broken -> clear. */
    public boolean justCleared() {
        return justCleared;
    }

    /** How many times the beam has been broken since the opmode started (or the last reset). */
    public int getTripCount() {
        return tripCount;
    }

    public void resetTripCount() {
        tripCount = 0;
        suppressedCount = 0;
        countedAny = false;     // the next break is never too soon after a reset
    }

    /**
     * How many accepted breaks the refractory timer threw away. Climbing with the trip count means
     * REFRACTORY_SEC is eating real pieces; climbing while the trip count is right means it is
     * doing its job.
     */
    public int getSuppressedCount() {
        return suppressedCount;
    }

    public boolean isConnected() {
        return channel != null;
    }

    public String getName() {
        return name;
    }

    public void telemetry() {
        if (channel == null) {
            telemetry.addData(name, "MISSING - configure \"" + name
                    + "\" as a Digital Device on a digital port");
            return;
        }
        telemetry.addData(name, broken ? "[ BROKEN ]" : "[ clear ]");
        telemetry.addData("  " + name + " trips", tripCount);
        if (suppressedCount > 0) {
            telemetry.addData("  " + name + " suppressed", "%d   (refractory %.0f ms)",
                    suppressedCount, REFRACTORY_SEC * 1000.0);
        }
        telemetry.addData("  " + name + " raw", channel.getState() ? "HIGH" : "LOW");
    }
}
