package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;

/*
 * One-tap heading lock. start() begins an alignment; call update() every loop until it's done.
 *
 * It turns to the target fast, slows as it gets close, and corrects back if it swings past. It's
 * only LOCKED once it's within TOLERANCE_DEG and has stayed stopped there for SETTLE_SECONDS.
 * If the robot is stuck just short (friction), the push builds up until it moves.
 *
 * All angles are radians, counterclockwise-positive. No hardware in here: it can be simulated.
 */
@Config
public class LockOnAim {

    public static double KP = 2.3;            // turn power per radian of error
    public static double KD = 0.22;           // slows it down, per rad/s of turning speed
    public static double MAX_TURN = 1.0;
    public static double KS = 0.05;           // always added, to get past friction
    public static double STUCK_RAMP = 2.0;    // extra power added per second while it isn't turning
    public static double STUCK_MAX = 0.3;     // most extra power added that way
    public static double STUCK_FADE = 0.6;    // and how fast it fades once it's turning
    public static double TOLERANCE_DEG = 1.5;
    public static double STOPPED_DEG_PER_S = 8;
    public static double SETTLE_SECONDS = 0.08;
    public static double TIMEOUT_SECONDS = 1.2; // most time one alignment can take (was 2.5)

    public enum State { IDLE, TURNING, LOCKED, TIMED_OUT }

    private State state = State.IDLE;
    private double startTime, lastTime, settledSince, boost, lastSign;

    public void start(double nowSeconds) {
        state = State.TURNING;
        startTime = lastTime = nowSeconds;
        settledSince = Double.NaN;
        boost = 0;
        lastSign = 0;
    }

    public void cancel() {
        state = State.IDLE;
    }

    public State state() {
        return state;
    }

    public boolean active() {
        return state == State.TURNING;
    }

    /*
     * error = target heading - heading, rate = how fast the robot is turning now.
     * Returns the turn power, counterclockwise-positive (0 when it isn't turning).
     */
    public double update(double error, double rate, double nowSeconds) {
        return update(error, rate, nowSeconds, SETTLE_SECONDS);
    }

    // settleSeconds: how long it must stay stopped on target before it's locked.
    public double update(double error, double rate, double nowSeconds, double settleSeconds) {
        if (!active()) {
            return 0;
        }
        double dt = Math.max(0, Math.min(0.1, nowSeconds - lastTime));
        lastTime = nowSeconds;
        boolean stopped = Math.abs(Math.toDegrees(rate)) <= STOPPED_DEG_PER_S;

        boolean onTarget = Math.abs(Math.toDegrees(error)) <= TOLERANCE_DEG;

        // Out of time, whatever it's doing: stop here. It still counts as locked if it's on target.
        if (nowSeconds - startTime >= TIMEOUT_SECONDS) {
            state = onTarget ? State.LOCKED : State.TIMED_OUT;
            return 0;
        }
        if (onTarget) {
            // On target: let the brakes stop it, and lock once it has stayed stopped.
            boost = 0;
            if (!stopped) {
                settledSince = Double.NaN;
            } else if (Double.isNaN(settledSince)) {
                settledSince = nowSeconds;
            } else if (nowSeconds - settledSince >= settleSeconds) {
                state = State.LOCKED;
            }
            return 0;
        }
        settledSince = Double.NaN;
        // Builds up while it isn't turning, fades once it is; gone if it swung past the target.
        if (Math.signum(error) != lastSign) boost = 0;
        lastSign = Math.signum(error);
        boost = stopped ? Math.min(STUCK_MAX, boost + STUCK_RAMP * dt) : Math.max(0, boost - STUCK_FADE * dt);
        double turn = KP * error - KD * rate + Math.copySign(KS + boost, error);
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));
    }
}
