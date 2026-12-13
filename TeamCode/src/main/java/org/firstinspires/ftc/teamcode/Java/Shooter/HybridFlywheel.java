package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;

/*
 * Hybrid bang-bang + PIDF flywheel control.
 *
 *   FULL   wheel is FULL_ON or more below target: full motor power (spin-up, and the moment a
 *          ball slows the wheel). Ends FULL_OFF before the target so it doesn't overshoot.
 *   PIDF   close to target: the hub's normal velocity PIDF holds it (F is voltage compensated by
 *          LauncherVoltageComp).
 *   COAST  wheel is COAST_ON or more above target: no power, so it slows down on its own.
 *
 * FULL and COAST are done by changing the speed sent to setVelocity(), not by switching the motor
 * mode, so there's no hiccup between them and the PIDF stays loaded.
 *
 * ENABLED = false goes back to the old control (PIDF + FireFeedforward boost), unchanged.
 *
 * Every number here can be changed live in FTC Dashboard (Config > HybridFlywheel). Dashboard
 * changes are lost when the app restarts, so copy good values into this file.
 *
 * TUNING (watch "Flywheel Actual RPM" on the dashboard graph while firing 4 balls):
 *   Overshoots the target after a ball     -> raise FULL_OFF
 *   Creeps slowly up the last bit          -> lower FULL_OFF (keep it below FULL_ON)
 *   Flickers FULL / PIDF while not firing  -> raise FULL_ON
 *   Balls 2-4 short, ball 1 good           -> raise BURST_EXTRA
 */
@Config
public class HybridFlywheel {

    public static boolean ENABLED = true;

    // All in ticks/s. Keep FULL_OFF below FULL_ON, and COAST_OFF below COAST_ON.
    public static double FULL_ON = 60;
    public static double FULL_OFF = 35;
    public static double COAST_ON = 100;
    public static double COAST_OFF = 40;

    // Extra target speed for the rest of a burst once the first ball has slowed the wheel.
    public static double BURST_EXTRA = 0;

    // Far above any shot speed, so the hub's PIDF output is pinned at 100%.
    private static final int FULL_POWER_COMMAND = 2800;

    public enum Mode { OFF, FULL, PIDF, COAST }

    private final FireFeedforward fireFeedforward;
    private Mode mode = Mode.OFF;
    private boolean ballSeen = false;

    // feedforward: the FireFeedforward boost used when ENABLED is false.
    public HybridFlywheel(double feedforward) {
        fireFeedforward = new FireFeedforward(feedforward);
    }

    /*
     * Call once per loop. Returns the speed to send to launcher.setVelocity().
     *   target  the speed this shot needs
     *   actual  launcher.getVelocity()
     *   firing  true while balls are being fed in
     */
    public int command(int target, double actual, boolean firing) {
        // Always updated: it also records the burst stats shown on telemetry.
        int oldCommand = fireFeedforward.command(target, actual, firing);
        if (!ENABLED) {
            mode = Mode.PIDF;
            return oldCommand;
        }
        if (target <= 0) {
            mode = Mode.OFF;
            ballSeen = false;
            return 0;
        }

        ballSeen = firing && (ballSeen || target - actual >= FULL_ON);
        double goal = target + (ballSeen ? BURST_EXTRA : 0);
        double below = goal - actual;

        if (below >= FULL_ON || (mode == Mode.FULL && below > FULL_OFF)) {
            mode = Mode.FULL;
        } else if (below <= -COAST_ON || (mode == Mode.COAST && below < -COAST_OFF)) {
            mode = Mode.COAST;
        } else {
            mode = Mode.PIDF;
        }

        switch (mode) {
            case FULL:
                return FULL_POWER_COMMAND;
            case COAST:
                // The command where the hub's F and P terms cancel out, i.e. zero power.
                return (int) Math.round(actual * LauncherVoltageComp.P
                        / (LauncherVoltageComp.P + LauncherVoltageComp.BASE_F));
            default:
                return (int) Math.round(goal);
        }
    }

    public Mode mode() {
        return mode;
    }

    // One line for telemetry.
    public String status() {
        if (!ENABLED) {
            return fireFeedforward.boosting()
                    ? String.format("old PIDF, boost +%.0f ticks/s", fireFeedforward.boost()) : "old PIDF";
        }
        return "hybrid: " + mode;
    }

    // Wheel speed just before the current/last burst started.
    public double readySpeed() {
        return fireFeedforward.readySpeed();
    }

    // Lowest wheel speed during the last finished burst (NaN before the first burst).
    public double lowestLastBurst() {
        return fireFeedforward.lowestLastBurst();
    }
}
