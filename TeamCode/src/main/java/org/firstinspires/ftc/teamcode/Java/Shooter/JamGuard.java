package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

/*
 * Clears intake jams for NewRapidFireTeleop. A stuck motor draws a lot of current: after STUCK_SECONDS
 * of that the intake runs backward for a moment, then tries again. After MAX_TRIES in a row it stops
 * until the driver lets go of the button (the robot is probably full).
 */
@Config
public class JamGuard {

    public static boolean ENABLED = true;
    // Not measured on our robot. A goBILDA motor draws about 9 A when it can't turn at all. If the
    // intake backs up with nothing stuck, raise it (graph "Balls amps").
    public static double STUCK_AMPS = 7;
    public static double IGNORE_START_SECONDS = 0.4, STUCK_SECONDS = 0.3, REVERSE_SECONDS = 0.15;
    public static int MAX_TRIES = 3;
    // Running fine for this long: the next jam counts as a new one.
    public static double CLEAR_SECONDS = 1;

    private boolean intaking = false, givenUp = false;
    private double runningSince, stuckSince = Double.NaN, reverseUntil = -1, lastJam = -10;
    private int tries = 0, jams = 0;

    // Returns the intake power to use. wanted = false when the driver isn't intaking.
    public double power(boolean wanted, double normalPower, double amps, double now) {
        if (!wanted || !ENABLED) {
            intaking = givenUp = false;
            tries = 0;
            reverseUntil = -1;
            return normalPower;
        }
        if (!intaking) {
            intaking = true;
            runningSince = now;
            stuckSince = Double.NaN;
        }
        if (now < reverseUntil) {
            runningSince = now; // starting forward again also draws a lot
            stuckSince = Double.NaN;
            return -normalPower;
        }
        if (givenUp) {
            return 0;
        }
        if (now - runningSince < IGNORE_START_SECONDS || amps < STUCK_AMPS) {
            stuckSince = Double.NaN;
            if (now - lastJam > CLEAR_SECONDS + IGNORE_START_SECONDS) {
                tries = 0;
            }
        } else if (Double.isNaN(stuckSince)) {
            stuckSince = now;
        } else if (now - stuckSince > STUCK_SECONDS) {
            stuckSince = Double.NaN;
            if (++tries > MAX_TRIES) {
                givenUp = true;
                return 0;
            }
            jams++;
            lastJam = now;
            reverseUntil = now + REVERSE_SECONDS;
            return -normalPower;
        }
        return normalPower;
    }

    public String status() {
        return !ENABLED ? "off" : givenUp ? "STOPPED: stuck or full, let go of A" : jams + " jams cleared";
    }
}
