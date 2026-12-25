package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;
import java.util.List;

/*
 * How much faster than normal the wheel should be when a rapid fire volley starts. No hardware, so
 * it can be simulated.
 *
 * With no pause between balls the wheel can't fully recover, so each ball leaves a bit slower than the
 * one before. Starting a little fast puts the balls on both sides of the right speed instead of all
 * under it. How much is needed depends on the balls and the battery, so it's learned: every
 * volley it notes the wheel speed as each ball hit, and moves the boost so their average is right.
 */
@Config
public class RapidFireBoost {

    // Boost for the first volley (ticks/s): 0, since a 25 g pollen should only slow our wheel by about
    // 50 (72 mm Hogback + five 551 g cm2 weights, calculated, not measured).
    // MIN and MAX limit what it can learn. It goes under 0 if
    // the balls barely slow the wheel: full power then runs it a little fast.
    public static double START_BOOST = 0, MIN_BOOST = -30, MAX_BOOST = 60;
    // Share of the error fixed after each volley. 0 = never learn, always START_BOOST.
    public static double LEARN = 0.5;
    // Only learn from volleys with at least this many balls.
    public static int MIN_BALLS = 3;
    // A ball = the speed falls this much from its peak. It must climb this much before the next one.
    public static double FALL_TPS = 25, CLIMB_TPS = 10;

    private double boost = START_BOOST;
    private double wanted, peak, low;
    private boolean falling;
    private final List<Double> errors = new ArrayList<>(); // each ball: wheel speed minus wanted

    // wanted = the speed one ball needs, without the boost.
    public void start(double wanted, double measured) {
        this.wanted = wanted;
        peak = low = measured;
        falling = false;
        errors.clear();
    }

    // Every loop while the balls are being shot.
    public void update(double measured) {
        if (falling) {
            low = Math.min(low, measured);
            if (measured > low + CLIMB_TPS) {
                falling = false;
                peak = measured;
            }
        } else {
            peak = Math.max(peak, measured);
            if (measured < peak - FALL_TPS) {
                errors.add(peak - wanted);
                falling = true;
                low = measured;
            }
        }
    }

    // The volley is over: learn from it.
    public void finish() {
        if (errors.size() < MIN_BALLS) {
            return;
        }
        double average = 0;
        for (double e : errors) {
            average += e / errors.size();
        }
        boost = Math.max(MIN_BOOST, Math.min(MAX_BOOST, boost - LEARN * average));
    }

    public double boost() {
        return Math.max(MIN_BOOST, Math.min(MAX_BOOST, boost));
    }

    // Each ball of the last volley: how far off the wanted speed the wheel was (ticks/s).
    public String lastVolley() {
        if (errors.isEmpty()) {
            return "none yet";
        }
        StringBuilder s = new StringBuilder();
        for (double e : errors) {
            s.append(String.format("%+.0f  ", e));
        }
        return s.toString();
    }
}
