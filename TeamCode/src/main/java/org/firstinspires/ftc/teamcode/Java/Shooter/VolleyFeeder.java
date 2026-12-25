package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

/*
 * When to push each ball into the flywheel. The LM3 teleop and the 2Tip autos both use this, so
 * they shoot the same way. No hardware, so it can be simulated.
 *
 * FIRST BALL: once the wheel is at speed (not too slow, not too fast), or after START_MAX_WAIT.
 * NEXT BALLS: a ball slows the wheel. The next one is held until the wheel will be back at speed by
 * the time that ball reaches it, or for HOLD_MAX seconds.
 */
@Config
public class VolleyFeeder {

    public static double START_BELOW_TPS = 10, START_ABOVE_TPS = 25, START_MAX_WAIT = 0.5;
    // The next ball needs this long to reach the wheel, so it's fed this much early (seconds).
    public static double BALL_TRAVEL_SECONDS = 0.05;
    // Hold when the wheel is this far under target (or a hit is noticed), until it's this close.
    public static double HOLD_BELOW_TPS = 40, FEED_BELOW_TPS = 10, HOLD_MAX = 0.25;

    private boolean feeding = false, holding = false, mayHold = true;
    private int target = 0;
    private double startTime, holdTime, lastHitTime, lowest;

    // waited = seconds since the robot was aimed and the shot was asked for.
    public static boolean wheelReady(FlywheelController wheel, double target, double waited) {
        double over = wheel.speed() - target;
        return (over >= -START_BELOW_TPS && over <= START_ABOVE_TPS) || waited > START_MAX_WAIT;
    }

    // Lets the first ball through. The target speed stays the same until stop().
    public void start(int target, double measured, double now) {
        this.target = target;
        feeding = true;
        holding = false;
        mayHold = true;
        startTime = lastHitTime = now;
        lowest = measured;
    }

    public void stop() {
        feeding = false;
        holding = false;
    }

    // Call every loop while feeding, after wheel.update().
    public void update(FlywheelController wheel, double measured, double now) {
        if (!feeding) {
            return;
        }
        lowest = Math.min(lowest, measured);
        if (wheel.hitNow()) {
            lastHitTime = now;
        }
        if (holding) {
            boolean ready = wheel.speedAfterFullPower(BALL_TRAVEL_SECONDS) >= target - FEED_BELOW_TPS;
            if (ready || now - holdTime > HOLD_MAX) {
                holding = false; // the wheel is still climbing: mayHold stays off until it's back
            }
        } else if (wheel.hitNow() || (mayHold && measured <= target - HOLD_BELOW_TPS)) {
            holding = true;
            mayHold = false;
            holdTime = now;
        } else if (measured >= target - FEED_BELOW_TPS) {
            mayHold = true;
        }
    }

    // Balls are being shot (including the short holds between them).
    public boolean feeding() {
        return feeding;
    }

    // Run the transfer right now.
    public boolean push() {
        return feeding && !holding;
    }

    public int target() {
        return target;
    }

    public double seconds(double now) {
        return now - startTime;
    }

    // Seconds since a ball last hit the wheel (or since the start, before the first one).
    public double sinceHit(double now) {
        return now - lastHitTime;
    }

    // How far under target the wheel dropped.
    public double biggestDrop() {
        return target - lowest;
    }
}
