package org.firstinspires.ftc.teamcode.Java.Shooter;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/*
 * Flywheel control. BANG_BANG picks which kind:
 *
 * BANG_BANG = true (used now): no PIDF, the code sets the motor power itself.
 *   FULL   once the wheel drops FULL_DROP below the target: full power until it's back at the target
 *   HOLD   the rest of the time: KV x target, just under what's needed to stay at that speed
 *   COAST  COAST_ON or more above the target: no power
 *   KV too high = the wheel sits above the target and never reads "ready": lower it.
 *   KV too low  = bigger speed wobble: raise it.
 *
 * BANG_BANG = false: the hybrid, bang-bang + PIDF.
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
 * ENABLED = false (with BANG_BANG = false) goes back to the old control (PIDF + FireFeedforward boost), unchanged.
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

    public static boolean BANG_BANG = true;

    // How far the speed must drop (ticks/s) before full power kicks in. Keep it under 50, the
    // "ready to fire" tolerance, or READY will flicker.
    public static double FULL_DROP = 40;

    // Holding power per tick/s. Full power tops out near 2279 ticks/s, so exact would be 0.00044;
    // this is 7% less on purpose, so the wheel can't settle above the target.
    public static double KV = 0.00041;

    public static boolean ENABLED = true;

    // All in ticks/s. Keep FULL_OFF below FULL_ON, and COAST_OFF below COAST_ON.
    public static double FULL_ON = 60;
    public static double FULL_OFF = 35;
    // COAST_ON must stay under BasicTeleopLM1.READY_OVER_TPS (75): between the two, the wheel
    // reads NOT READY but still gets holding power, so it slows down very slowly.
    public static double COAST_ON = 60;
    public static double COAST_OFF = 40;

    // Volley mode (bang-bang only; the Pedro autos turn it on, the teleop doesn't):
    //   not firing: full power once AUTO_FULL_DROP below target (not FULL_DROP), so the wheel
    //               waits right near the target instead of 0-40 under it (ball 1 was short).
    //   firing:     full power the whole volley unless AUTO_FIRE_FULL_UNTIL or more above target,
    //               so the wheel recovers as fast as it can between balls (ball 4 was short).
    public static double AUTO_FULL_DROP = 15;
    public static double AUTO_FIRE_FULL_UNTIL = 20;
    public boolean volleyMode = false;

    // Reverse bang-bang (bang-bang only; only the LM3 teleop turn it on): when the wheel is
    // REVERSE_ON or more over the target and no balls are being fired, the motor runs BACKWARD at
    // REVERSE_POWER to slow it down fast, until it's within REVERSE_OFF of the target.
    // Too much and the wheel undershoots / the motor draws a lot of current: lower REVERSE_POWER.
    public static double REVERSE_ON = 30;
    public static double REVERSE_OFF = 10;
    public static double REVERSE_POWER = 0.4;
    public boolean reverseBrake = false;
    private boolean reversing = false;

    // Extra target speed for the rest of a burst once the first ball has slowed the wheel.
    public static double BURST_EXTRA = 0;

    // Far above any shot speed, so the hub's PIDF output is pinned at 100%.
    private static final int FULL_POWER_COMMAND = 2800;

    public enum Mode { OFF, FULL, PIDF, COAST, HOLD, REVERSE }

    private final FireFeedforward fireFeedforward;
    private Mode mode = Mode.OFF;
    private boolean ballSeen = false;
    private double power = 0; // bang-bang motor power
    private boolean pushing = false; // bang-bang is at full power until the target is reached

    // feedforward: the FireFeedforward boost used when ENABLED is false.
    public HybridFlywheel(double feedforward) {
        fireFeedforward = new FireFeedforward(feedforward);
    }

    /*
     * Call once per loop: runs the launcher motor. Returns the speed asked for, for the graphs.
     *   target  the speed this shot needs
     *   actual  launcher.getVelocity()
     *   firing  true while balls are being fed in
     */
    public int drive(DcMotorEx launcher, LauncherVoltageComp voltageComp, int target, double actual, boolean firing) {
        int command = command(target, actual, firing); // also records the burst stats
        if (!BANG_BANG) {
            launcher.setVelocity(command);
            return command;
        }
        double fullDrop = volleyMode ? AUTO_FULL_DROP : FULL_DROP;
        reversing = reverseBrake && target > 0 && !firing
                && (actual >= target + REVERSE_ON || (reversing && actual > target + REVERSE_OFF));
        if (reversing) {
            mode = Mode.REVERSE;
            power = -REVERSE_POWER;
        } else if (target <= 0) {
            mode = Mode.OFF;
            power = 0;
        } else if (volleyMode && firing && actual < target + AUTO_FIRE_FULL_UNTIL) {
            mode = Mode.FULL;
            power = 1;
        } else if (actual <= target - fullDrop || (pushing && actual < target)) {
            mode = Mode.FULL;
            power = 1;
        } else if (actual >= target + COAST_ON) {
            mode = Mode.COAST;
            power = 0;
        } else {
            mode = Mode.HOLD;
            // More power on a low battery, same scaling as the PIDF's F.
            power = Math.min(1, KV * target * voltageComp.f() / LauncherVoltageComp.BASE_F);
        }
        // In this mode setPower() is plain motor power. The encoder still reads speed.
        if (launcher.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        pushing = mode == Mode.FULL;
        launcher.setPower(power);
        return Math.max(0, target);
    }

    // Motor power the bang-bang control is using, 0 to 1.
    public double power() {
        return power;
    }

    /*
     * The hybrid / old control. Returns the speed to send to launcher.setVelocity().
     *   target  the speed this shot needs
     *   actual  launcher.getVelocity()
     *   firing  true while balls are being fed in
     */
    private int command(int target, double actual, boolean firing) {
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
        if (BANG_BANG) {
            return String.format("bang-bang: %s (%.0f%%)", mode, power * 100);
        }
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
