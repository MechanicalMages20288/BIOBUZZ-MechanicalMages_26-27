package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

/*
 * Guesses how many balls are in the robot from motor current. There is no ball sensor, so treat
 * the number as a prediction.
 *
 *   +1  while intaking, when the intake (or transfer) motor's current jumps above its normal
 *       running current: a ball squeezing in loads the motor for a moment.
 *   -1  while firing, when the flywheel slows down sharply: a ball just left.
 *    0  after firing for EMPTY_AFTER_FIRING seconds, or outtaking for EMPTY_AFTER_OUTTAKE.
 *
 * "Normal running current" (the baseline) is learned while the motor runs with no ball going in.
 *
 * TUNING: every number can be changed live in FTC Dashboard (Config > BallCounter). Graph
 * "Balls amps", "Balls trigger amps" and "Balls predicted", then intake one ball at a time:
 *   A ball's jump doesn't reach the trigger line   -> lower SPIKE_ON
 *   It counts with no ball going in                -> raise SPIKE_ON
 *   One ball counts as two                         -> raise MIN_GAP
 *   Two quick balls count as one                   -> lower MIN_GAP, or raise SPIKE_OFF
 *   Intake current shows no jump                   -> try USE_TRANSFER_MOTOR
 */
@Config
public class BallCounter {

    public static boolean ENABLED = true;
    // Which motor's current to watch: false = intake, true = transfer.
    public static boolean USE_TRANSFER_MOTOR = false;

    public static int MAX_BALLS = 4;

    // ---------- Intaking (amps, seconds) ----------
    public static double SPIKE_ON = 1.0;     // this far above the baseline = a ball
    public static double SPIKE_OFF = 0.5;    // back under this = that ball is through
    public static double MIN_GAP = 0.15;     // shortest time between two balls
    public static double START_IGNORE = 0.3; // motors draw a lot for a moment when they start
    // A jump that lasts this long isn't a ball going in (a ball is resting on the rollers, or a
    // jam), so it becomes the new baseline and the next ball can still be seen.
    public static double LONG_SPIKE = 0.6;

    // ---------- Firing (ticks/s, seconds) ----------
    public static double SHOT_DROP = 60;     // flywheel drop that means a ball left
    public static double SHOT_RECOVER = 30;  // flywheel must climb this much before the next one
    public static double EMPTY_AFTER_FIRING = 2.0;
    public static double EMPTY_AFTER_OUTTAKE = 0.7;

    public enum Action { IDLE, INTAKING, FIRING, OUTTAKING }

    private int balls = 0;
    private Action action = Action.IDLE;
    private double actionStart = 0;

    private double amps = 0;
    private double baseline = Double.NaN;
    private boolean inSpike = false;
    private double spikeStart = 0;
    private double lastBallTime = -10;
    private int readingsAbove = 0;
    private double lastTime = 0;

    private double wheelHigh = 0;
    private double wheelLow = 0;
    private boolean wheelDropping = false;

    /*
     * Call once per loop.
     *   now         time in seconds (any clock that only goes up)
     *   newAction   what the robot is doing this loop
     *   motorAmps   current of the watched motor (only used while INTAKING)
     *   wheelSpeed  flywheel speed in ticks/s (only used while FIRING)
     */
    public void update(double now, Action newAction, double motorAmps, double wheelSpeed) {
        double dt = Math.max(0, Math.min(0.1, now - lastTime));
        lastTime = now;
        if (newAction != action) {
            action = newAction;
            actionStart = now;
            baseline = Double.NaN;
            inSpike = false;
            readingsAbove = 0;
            wheelHigh = wheelSpeed;
            wheelDropping = false;
        }
        double elapsed = now - actionStart;

        switch (action) {
            case INTAKING:
                amps = motorAmps;
                if (elapsed >= START_IGNORE) {
                    watchIntake(now, dt);
                }
                break;
            case FIRING:
                watchFlywheel(wheelSpeed);
                if (elapsed >= EMPTY_AFTER_FIRING) {
                    balls = 0;
                }
                break;
            case OUTTAKING:
                if (elapsed >= EMPTY_AFTER_OUTTAKE) {
                    balls = 0;
                }
                break;
            default:
                break;
        }
    }

    private void watchIntake(double now, double dt) {
        if (Double.isNaN(baseline)) {
            baseline = amps;
            return;
        }
        double above = amps - baseline;

        if (inSpike) {
            if (above < SPIKE_OFF) {
                inSpike = false;
            } else if (now - spikeStart > LONG_SPIKE) {
                baseline = amps;
                inSpike = false;
            }
            return; // the baseline doesn't move while a ball is going in
        }

        if (above >= SPIKE_ON) {
            // Two readings in a row, so a single noisy one doesn't count.
            readingsAbove++;
            if (readingsAbove >= 2 && now - lastBallTime >= MIN_GAP) {
                inSpike = true;
                spikeStart = now;
                lastBallTime = now;
                balls = Math.min(MAX_BALLS, balls + 1);
                readingsAbove = 0;
            }
            return;
        }
        readingsAbove = 0;
        // Follow drops quickly and rises slowly, so the start of a ball's jump isn't absorbed.
        double seconds = above < 0 ? 0.1 : 1.0;
        baseline += above * Math.min(1, dt / seconds);
    }

    private void watchFlywheel(double speed) {
        if (!wheelDropping) {
            wheelHigh = Math.max(wheelHigh, speed);
            if (wheelHigh - speed >= SHOT_DROP) {
                wheelDropping = true;
                wheelLow = speed;
                balls = Math.max(0, balls - 1);
            }
        } else {
            wheelLow = Math.min(wheelLow, speed);
            if (speed - wheelLow >= SHOT_RECOVER) {
                wheelDropping = false;
                wheelHigh = speed;
            }
        }
    }

    // Every ball was seen leaving.
    public void setEmpty() {
        balls = 0;
    }

    public int balls() {
        return balls;
    }

    public double amps() {
        return amps;
    }

    // Current that counts as a ball right now (NaN until the baseline is known).
    public double triggerAmps() {
        return baseline + SPIKE_ON;
    }

    public String status() {
        if (!ENABLED) {
            return "off";
        }
        return balls + " of " + MAX_BALLS + (balls >= MAX_BALLS ? "  FULL" : "");
    }
}
