package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;

/*
 * Heading controller for the LM3 teleop. Pure math, so it can be simulated. Starts from LockOnAim's
 * tuned gains (KP, KD, KS, stuck push) and adds:
 *   - LEAD: aims with where the robot will be facing a moment from now, so it brakes on time.
 *   - TRACKING: keeps the shooter on the hive while driving, turning ahead of the robot's motion.
 *   - WATCHING: after it locks it keeps checking, and re-aims by itself if the robot gets bumped.
 *   - A tolerance that widens to the hit window over time, so it doesn't rock back and forth
 *     chasing a last degree that doesn't matter.
 *
 * Angles are radians, counterclockwise-positive.
 */
@Config
public class AimController {

    public static double LEAD_SECONDS = 0.08;
    public static double RATE_FEEDFORWARD = 0.12; // turn power per rad/s, to keep up while driving
    public static double LOCK_DEG = 1.5;
    // The tolerance starts at LOCK_DEG and widens to the hit window between these times (seconds).
    public static double WIDEN_FROM = 0.4, WIDEN_TO = 0.8;
    // How fast the extra friction push fades once the robot is turning (power per second).
    public static double PUSH_FADE = 3.0;
    // Bumped off target: this far outside the hit window, for this long, at most this many times.
    public static double REAIM_EXTRA_DEG = 0.5;
    public static double REAIM_AFTER_SECONDS = 0.12;
    public static int MAX_REAIMS = 2;
    // Out of time but still turning: wait at most this long for it to stop.
    public static double STOP_SECONDS = 0.25;

    public enum State { IDLE, TRACKING, TURNING, LOCKED, TIMED_OUT }

    private State state = State.IDLE;
    private double startTime, lastTime, settledSince, offSince, boost, lastSign;
    private int reaims;

    // One alignment: turn to the hive, stop, lock.
    public void start(double now) {
        reaims = 0;
        turn(now);
    }

    private void turn(double now) {
        state = State.TURNING;
        startTime = lastTime = now;
        settledSince = offSince = Double.NaN;
        boost = lastSign = 0;
    }

    // Keep facing the hive until start() or cancel().
    public void track(double now) {
        if (state != State.TRACKING) {
            turn(now);
            state = State.TRACKING;
        }
    }

    public void cancel() {
        state = State.IDLE;
    }

    public State state() {
        return state;
    }

    // Turning the robot right now.
    public boolean active() {
        return state == State.TURNING || state == State.TRACKING;
    }

    public boolean locked() {
        return state == State.LOCKED;
    }

    /*
     * error         how far it still has to turn       rate    how fast it's turning
     * neededRate    how fast the hive's direction is changing because the robot is driving
     * windowRad     error that still scores            canReaim  false while balls are being fed
     * Returns the turn power, counterclockwise-positive.
     */
    public double update(double error, double rate, double neededRate, double windowRad,
                         double settleSeconds, boolean canReaim, double now) {
        double dt = Math.max(0, Math.min(0.1, now - lastTime));
        lastTime = now;
        double off = Math.abs(error);

        if (state == State.LOCKED) {
            if (!canReaim || off <= windowRad + Math.toRadians(REAIM_EXTRA_DEG)) {
                offSince = Double.NaN;
            } else if (Double.isNaN(offSince)) {
                offSince = now;
            } else if (now - offSince >= REAIM_AFTER_SECONDS && reaims < MAX_REAIMS) {
                reaims++;
                turn(now);
            }
        }
        if (!active()) {
            return 0;
        }

        boolean stopped = Math.abs(Math.toDegrees(rate)) <= LockOnAim.STOPPED_DEG_PER_S;
        if (state == State.TURNING) {
            double overtime = now - startTime - LockOnAim.TIMEOUT_SECONDS;
            if (overtime >= 0) {
                // Out of time: stop turning, and judge where it ends up once it has stopped.
                if (!stopped && overtime < STOP_SECONDS) {
                    return 0;
                }
                state = off <= Math.max(windowRad, Math.toRadians(LOCK_DEG)) ? State.LOCKED : State.TIMED_OUT;
                return 0;
            }
            double widen = Math.max(0, Math.min(1, (now - startTime - WIDEN_FROM) / (WIDEN_TO - WIDEN_FROM)));
            double tight = Math.toRadians(LOCK_DEG);
            if (off <= tight + widen * Math.max(0, windowRad - tight)) {
                // On target: the motors brake it to a stop. Locked once it has stayed stopped.
                boost = 0;
                if (!stopped) {
                    settledSince = Double.NaN;
                } else if (Double.isNaN(settledSince)) {
                    settledSince = now;
                } else if (now - settledSince >= settleSeconds) {
                    state = State.LOCKED;
                }
                return 0;
            }
            settledSince = Double.NaN;
        }

        double ahead = error - (rate - neededRate) * LEAD_SECONDS;
        double sign = Math.signum(error);
        if (sign != lastSign) boost = 0;
        lastSign = sign;
        boost = stopped && state == State.TURNING
                ? Math.min(LockOnAim.STUCK_MAX, boost + LockOnAim.STUCK_RAMP * dt)
                : Math.max(0, boost - PUSH_FADE * dt);
        // While tracking, the friction push fades out near the target so it can't chatter.
        double push = (LockOnAim.KS + boost) * (state == State.TRACKING
                ? Math.min(1, off / Math.toRadians(2 * LOCK_DEG)) : 1);
        double turn = LockOnAim.KP * ahead - LockOnAim.KD * (rate - neededRate)
                + RATE_FEEDFORWARD * neededRate + sign * push;
        return Math.max(-LockOnAim.MAX_TURN, Math.min(LockOnAim.MAX_TURN, turn));
    }
}
