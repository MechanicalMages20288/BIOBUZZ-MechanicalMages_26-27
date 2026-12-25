package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;
import java.util.List;

/*
 * How fast to push the balls in, for NewRapidFireTeleop: as fast as the wheel can take, no faster.
 * No hardware, so it can be simulated.
 *
 * Every ball slows the wheel. Pushed in too close together, each one leaves slower than the one
 * before and lands shorter. So after every volley this looks at the wheel speed each ball got and at the
 * time between balls, and changes two things for the next volley:
 *   PACE   transfer power: slower if the balls got weaker and weaker, faster if there was room
 *   BOOST  how much over the normal speed the wheel starts, so the balls are spread evenly
 *          around the right speed instead of all being under it
 * During a volley it also slows the transfer if the wheel is much slower than planned.
 *
 * What it learned is kept until the Robot Controller app restarts.
 */
@Config
public class VolleyPacer {

    // Transfer power for the first volley, and the limits. Not measured: 0.6 is a guess that puts
    // our balls about 0.09 s apart. Once the "Pace" telemetry line settles, put its number here.
    public static double START_PACE = 0.6, MIN_PACE = 0.35, MAX_PACE = 1.0;
    // The pace is for this much speed to spare (ticks/s from the target to the wheel's top speed: a 1400
    // shot on a full battery). A far shot or a low battery has less, recovers slower, and gets a slower pace.
    public static double NORMAL_HEADROOM = 1000;
    // Start overspeed (ticks/s) for the first volley, and the limits.
    public static double START_BOOST = 15, MIN_BOOST = -30, MAX_BOOST = 50;
    // How much slower the last ball may be than the first (ticks/s). 10 ticks/s is about 1 inch.
    // Smaller = more accurate but slower.
    public static double SPREAD_TPS = 20;
    // Share of the error fixed after each volley. 0 = never learn.
    public static double LEARN = 0.6;
    public static int MIN_BALLS = 3; // only learn from volleys with at least this many
    // Balls came so close together that their dips ran into each other: this much slower next time.
    public static double BLUR_STEP = 0.8;

    // During a volley: full pace until the wheel is SLOW_FROM under target, SLOWEST of it at SLOW_TO.
    public static double SLOW_FROM = 45, SLOW_TO = 110, SLOWEST = 0.4;

    // A ball = the speed falls FALL_TPS from its peak. It must climb CLIMB_TPS before the next one.
    public static double FALL_TPS = 25, CLIMB_TPS = 8;
    // One fall this much deeper than normal is several balls.
    public static double BLUR_TPS = 85;

    private static double learnedPace = Double.NaN, learnedBoost = Double.NaN;

    private double pace = Double.isNaN(learnedPace) ? START_PACE : learnedPace;
    private double boost = Double.isNaN(learnedBoost) ? START_BOOST : learnedBoost;

    private double wanted, peak, low, deepest, headroomScale = 1;
    private boolean falling;
    private final List<double[]> balls = new ArrayList<>(); // {time, wheel speed minus wanted}
    private String last = "none yet";

    // wanted = the speed one ball needs, without the boost. topSpeed = the wheel's at full power now.
    public void start(double wanted, double measured, double topSpeed) {
        headroomScale = Math.max(0.4, Math.min(1.4, (topSpeed - wanted) / NORMAL_HEADROOM));
        this.wanted = wanted;
        peak = low = measured;
        deepest = 0;
        falling = false;
        balls.clear();
    }

    // Every loop while the balls are being shot. measured = encoder speed.
    public void update(double measured, double now) {
        if (falling) {
            low = Math.min(low, measured);
            deepest = Math.max(deepest, peak - low);
            if (measured > low + CLIMB_TPS) {
                falling = false;
                peak = measured;
            }
        } else {
            peak = Math.max(peak, measured);
            if (measured < peak - FALL_TPS) {
                balls.add(new double[]{now, peak - wanted});
                falling = true;
                low = measured;
            }
        }
    }

    // Transfer power right now. wheelSpeed = best guess of the real speed (FlywheelController.speed()).
    public double power(double target, double wheelSpeed) {
        double over = (target - wheelSpeed - SLOW_FROM) / (SLOW_TO - SLOW_FROM);
        return Math.max(MIN_PACE, Math.min(MAX_PACE, pace() * headroomScale)) * (1 - (1 - SLOWEST) * Math.max(0, Math.min(1, over)));
    }

    // The volley was interrupted: its timing says nothing about the pace, so learn nothing.
    public void finishWithoutLearning() {
        last = describe() + " (interrupted)";
    }

    // The volley is over: learn from it. recovery = ticks/s the wheel wins back per second at full power.
    public void finish(double recovery) {
        last = describe();
        int n = balls.size();
        if (deepest > BLUR_TPS && n < 4) {
            pace *= 1 + (BLUR_STEP - 1) * Math.min(1, LEARN / 0.6);
        } else if (n >= MIN_BALLS && recovery > 100) {
            double gap = (balls.get(n - 1)[0] - balls.get(0)[0]) / (n - 1);
            double fallPerGap = (balls.get(0)[1] - balls.get(n - 1)[1]) / (n - 1);
            double wantedGap = Math.max(0.02, gap + (fallPerGap - SPREAD_TPS / 3) / recovery);
            double change = Math.max(0.6, Math.min(1.5, gap / wantedGap));
            pace *= 1 + LEARN * (change - 1);
            double average = 0;
            for (double[] b : balls) {
                average += b[1] / n;
            }
            boost -= LEARN * average;
        }
        learnedPace = pace = pace();
        learnedBoost = boost = boost();
    }

    // Forget everything learned.
    public void reset() {
        learnedPace = learnedBoost = Double.NaN;
        pace = START_PACE;
        boost = START_BOOST;
    }

    public double pace() {
        return Math.max(MIN_PACE, Math.min(MAX_PACE, pace));
    }

    public double boost() {
        return Math.max(MIN_BOOST, Math.min(MAX_BOOST, boost));
    }

    // Balls seen in this volley.
    public int count() {
        return balls.size();
    }

    // When the last one hit the wheel.
    public double lastBallTime() {
        return balls.isEmpty() ? Double.NaN : balls.get(balls.size() - 1)[0];
    }

    // Each ball of the last volley: how far off the wanted speed the wheel was, and the time they took.
    public String lastVolley() {
        return last;
    }

    private String describe() {
        if (balls.isEmpty()) {
            return "no balls seen";
        }
        StringBuilder s = new StringBuilder();
        for (double[] b : balls) {
            s.append(String.format("%+.0f  ", b[1]));
        }
        return s + String.format("in %.2f s", lastBallTime() - balls.get(0)[0]);
    }
}
