package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayDeque;

/*
 * The flywheel controller for the LM3 teleop. Pure math, no hardware, so it can be simulated.
 *
 * 1. OBSERVER. The encoder speed arrives late (the hub averages it over a moment). This runs a small
 *    model of the wheel next to the real one, compares the model's PAST speed with the late
 *    reading, and so knows the wheel's speed NOW. It also learns LOAD: the extra power the wheel
 *    really needs (friction, battery, wear), which would otherwise leave it under target.
 * 2. CONTROL
 *      BOOST  far under target, or shooting: full power (bang-bang, fastest possible)
 *      HOLD   near target: feedforward + learned load + proportional correction
 *      BRAKE  too fast: the correction gets stiffer and may run the motor gently backward
 * 3. SELF-TUNING. Every long spin-up measures how quickly the wheel really speeds up (tau).
 * 4. SHOT DETECTION. The wheel dropping below what the model expects = a ball just hit it.
 * 5. SAFETY. Encoder reads nothing at full power: switches to plain feedforward power.
 *
 * Speeds are ticks/s, power is -1 to 1.
 */
@Config
public class FlywheelController {

    // Wheel model: speed at full power on a 12.8 V battery, and how slowly it gets there (seconds).
    public static double FREE_SPEED = 2439;
    public static double START_TAU = 1.2; // replaced by the measured one after the first spin-up
    public static double NOMINAL_VOLTS = 12.8;

    // How old the encoder speed is when we read it (seconds).
    public static double SENSOR_DELAY = 0.04;
    // How quickly the model follows the encoder (smaller = faster), normally and after a ball hits.
    public static double TRUST_TIME = 0.10, TRUST_TIME_HIT = 0.03;
    // How quickly the load is learned, and the most it can be (share of full power).
    public static double LOAD_GAIN = 12.0, LOAD_MAX = 0.3;

    // BOOST starts this far under target and ends this close to it.
    public static double BOOST_ON = 40, BOOST_OFF = 8;
    // HOLD: power added per tick/s of error.
    public static double KP = 0.004;
    // BRAKE: starts this far over target, power per tick/s, and the hardest it may run backward.
    public static double BRAKE_ON = 15, BRAKE_KP = 0.010, BRAKE_MAX = 0.35;
    // While feeding: full power until this far over target.
    public static double FEED_FULL_UNTIL = 15;

    // A ball hit: the reading is this far under the model. Shortest time between two balls.
    public static double HIT_DROP = 25, HIT_GAP = 0.12;

    public enum Mode { OFF, BOOST, HOLD, BRAKE, NO_ENCODER }

    private Mode mode = Mode.OFF;
    private double lastTime = Double.NaN;
    private double speed = 0;  // best guess of the speed right now
    private double load = 0;
    private double tau = START_TAU;
    private boolean tauMeasured = false;
    private double power = 0, volts = NOMINAL_VOLTS;
    private final ArrayDeque<double[]> past = new ArrayDeque<>(); // {time, model speed}, oldest first

    private int hits = 0;
    private double lastHit = -10, lastMeasured = 0;
    private boolean hitNow = false;
    private boolean wasFeeding = false;

    private double fullSince = Double.NaN;            // since when it has been at full power
    private double tauTime = Double.NaN, tauSpeed = 0; // start of the spin-up being measured
    private double silentSince = Double.NaN;

    /*
     * Call once per loop. Returns the motor power.
     *   measured  the encoder speed    feeding  balls are being pushed into the wheel
     *   mayBrake  false once a volley has started (never slow down with balls on the way)
     */
    public double update(double now, double target, double measured, double batteryVolts,
                         boolean feeding, boolean mayBrake) {
        double dt = Double.isNaN(lastTime) ? 0 : Math.max(0, Math.min(0.1, now - lastTime));
        if (Double.isNaN(lastTime)) {
            speed = measured;
        }
        lastTime = now;
        volts = batteryVolts > 6 && batteryVolts < 16 ? batteryVolts : NOMINAL_VOLTS;

        observe(now, dt, measured, feeding);
        measureTau(now, measured, feeding);
        boolean noEncoder = encoderSilent(now, measured);

        double error = target - speed;
        double hold = target / FREE_SPEED + load;
        if (target <= 0) {
            mode = Mode.OFF;
            power = 0;
        } else if (noEncoder) {
            mode = Mode.NO_ENCODER;
            power = target / FREE_SPEED * NOMINAL_VOLTS / volts;
        } else if (feeding && error > -FEED_FULL_UNTIL) {
            mode = Mode.BOOST;
            power = 1;
        } else if (error > BOOST_ON || (mode == Mode.BOOST && error > BOOST_OFF)) {
            mode = Mode.BOOST;
            power = 1;
        } else if (error < -BRAKE_ON && mayBrake) {
            mode = Mode.BRAKE;
            // Continues smoothly from HOLD at the edge, then gets stiffer.
            power = (hold - KP * BRAKE_ON + BRAKE_KP * (error + BRAKE_ON)) * NOMINAL_VOLTS / volts;
            power = Math.max(-BRAKE_MAX, power);
        } else {
            mode = Mode.HOLD;
            power = Math.max(0, (hold + KP * error) * NOMINAL_VOLTS / volts);
        }
        power = Math.min(1, power);
        fullSince = power >= 0.99 ? (Double.isNaN(fullSince) ? now : fullSince) : Double.NaN;
        return power;
    }

    // Speed change per second at this power.
    private double accel(double atSpeed, double atPower) {
        return (FREE_SPEED * (atPower * volts / NOMINAL_VOLTS - load) - atSpeed) / tau;
    }

    private void observe(double now, double dt, double measured, boolean feeding) {
        speed = Math.max(0, speed + accel(speed, power) * dt);
        past.addLast(new double[]{now, speed});
        while (past.size() > 2 && now - past.peekFirst()[0] > 0.3) {
            past.removeFirst();
        }
        double surprise = measured - pastSpeed(now - SENSOR_DELAY);

        boolean falling = measured < lastMeasured - 10;
        lastMeasured = measured;
        if (feeding && !wasFeeding) {
            hits = 0;
        }
        wasFeeding = feeding || now - lastHit < 0.5; // short holds between balls are the same volley
        hitNow = feeding && surprise < -HIT_DROP && falling && now - lastHit > HIT_GAP;
        if (hitNow) {
            hits++;
            lastHit = now;
        }
        boolean settling = now - lastHit < HIT_GAP;
        double fix = surprise * (1 - Math.exp(-dt / (settling ? TRUST_TIME_HIT : TRUST_TIME)));
        speed = Math.max(0, speed + fix);
        for (double[] p : past) {
            p[1] += fix; // the past was wrong by the same amount: don't correct it twice
        }
        // Not learned from balls or full power, which would confuse it. It must also learn in BRAKE:
        // if the first guess is too strong, the wheel sits too fast there and this is what fixes it.
        if ((mode == Mode.HOLD || mode == Mode.BRAKE) && !feeding && !settling) {
            load -= LOAD_GAIN * surprise / FREE_SPEED * dt;
            load = Math.max(-LOAD_MAX, Math.min(LOAD_MAX, load));
        }
    }

    private double pastSpeed(double time) {
        double[] before = null;
        for (double[] p : past) {
            if (p[0] >= time) {
                if (before == null) return p[1];
                return before[1] + (p[1] - before[1]) * (time - before[0]) / (p[0] - before[0]);
            }
            before = p;
        }
        return speed;
    }

    // At steady full power the speed closes in on its top speed exponentially: that gives tau.
    private void measureTau(double now, double measured, boolean feeding) {
        double top = FREE_SPEED * volts / NOMINAL_VOLTS;
        boolean good = !Double.isNaN(fullSince) && now - fullSince > 0.1 && !feeding && measured > 250;
        if (!good) {
            tauTime = Double.NaN;
        } else if (Double.isNaN(tauTime)) {
            tauTime = now;
            tauSpeed = measured;
        } else if (measured - tauSpeed > 500 && measured < 0.8 * top) {
            double seen = (now - tauTime) / Math.log((top - tauSpeed) / (top - measured));
            seen = Math.max(0.3, Math.min(3, seen));
            tau = tauMeasured ? 0.5 * tau + 0.5 * seen : seen;
            tauMeasured = true;
            tauTime = Double.NaN;
        }
    }

    private boolean encoderSilent(double now, double measured) {
        if (Math.abs(measured) > 20) {
            silentSince = Double.NaN;
            return false;
        }
        if (mode == Mode.NO_ENCODER) {
            return true;
        }
        if (power < 0.9) {
            silentSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(silentSince)) {
            silentSince = now;
        }
        return now - silentSince > 1.0;
    }

    // Speed right now (not the late encoder reading).
    public double speed() {
        return speed;
    }

    // Speed this many seconds from now if it runs at full power until then.
    public double speedAfterFullPower(double seconds) {
        return speed + accel(speed, 1) * seconds;
    }

    // The fastest it could spin at full power with the battery and friction it has now.
    public double topSpeed() {
        return FREE_SPEED * (volts / NOMINAL_VOLTS - load);
    }

    // True for the one loop where a ball hit was noticed.
    public boolean hitNow() {
        return hitNow;
    }

    public int hits() {
        return hits;
    }

    public double load() {
        return load;
    }

    public double tau() {
        return tau;
    }

    public boolean tauMeasured() {
        return tauMeasured;
    }

    public double power() {
        return power;
    }

    public Mode mode() {
        return mode;
    }
}
