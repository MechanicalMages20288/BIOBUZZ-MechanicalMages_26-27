package org.firstinspires.ftc.teamcode.Java.Telemetry;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/*
 * Live graphs on FTC Dashboard: launcher target vs actual RPM, and current draw per component.
 *
 * HOW TO SEE THEM
 *   1. Connect the laptop to the robot's Wi-Fi.
 *   2. Open http://192.168.43.1:8080/dash (Control Hub).
 *   3. In the Graph view, tick the values to plot and press Start.
 *      RPM: "Target RPM", "Boosted target RPM", "Actual RPM".   Current: everything ending in "(A)".
 *      RPM is in the thousands and amps are small, so use a separate graph for each.
 *
 * Every current reading is an extra message to the hub, which slows the loop down. So each loop
 * reads only the launcher plus ONE other component, taking turns. The others hold their last
 * reading until their next turn.
 */
@Config
public class LiveGraphs {

    // false = send nothing and read no currents (no loop time used). Can be changed on the dashboard.
    public static boolean ENABLED = true;

    // Encoder ticks per launcher motor revolution. RPM here is the MOTOR's RPM.
    private static final double TICKS_PER_REV = 28;

    private interface CurrentReader {
        double amps();
    }

    private final DcMotorEx launcher;
    private final List<String> names = new ArrayList<>();
    private final List<CurrentReader> readers = new ArrayList<>();
    private final Map<String, Double> latestAmps = new LinkedHashMap<>();
    private int next = 0;

    /*
     *   otherMotors  configuration names of the other motors to plot. With none, only the
     *                launcher's current is read (used by the flywheel tuner).
     */
    public LiveGraphs(HardwareMap hardwareMap, DcMotorEx launcher, String... otherMotors) {
        this.launcher = launcher;
        for (String name : otherMotors) {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
            if (motor != null) {
                add(name + " (A)", () -> motor.getCurrent(CurrentUnit.AMPS));
            }
        }
        if (otherMotors.length > 0) {
            // A hub only measures all of its servo ports together, not each servo.
            int number = 1;
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                add("servos hub " + number++ + " (A)", () -> servoAmps(hub));
            }
        }
    }

    private void add(String name, CurrentReader reader) {
        names.add(name);
        readers.add(reader);
    }

    public static double toRpm(double ticksPerSecond) {
        return ticksPerSecond * 60 / TICKS_PER_REV;
    }

    /*
     * Call once per loop. Speeds are in ticks/s, the same as the rest of the code.
     *   target     the speed we want
     *   commanded  the speed actually sent to the motor (target + fire boost)
     *   actual     launcher.getVelocity(), from the motor's encoder
     */
    public void update(double target, double commanded, double actual) {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (!ENABLED || dashboard == null || !dashboard.isEnabled()) {
            return;
        }

        latestAmps.put("launcher (A)", launcher.getCurrent(CurrentUnit.AMPS));
        if (!readers.isEmpty()) {
            double amps = readers.get(next).amps();
            if (!Double.isNaN(amps)) {
                latestAmps.put(names.get(next), amps);
            }
            next = (next + 1) % readers.size();
        }

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Target RPM", toRpm(target));
        packet.put("Boosted target RPM", toRpm(commanded));
        packet.put("Actual RPM", toRpm(actual));
        for (Map.Entry<String, Double> reading : latestAmps.entrySet()) {
            packet.put(reading.getKey(), reading.getValue());
        }
        dashboard.sendTelemetryPacket(packet);
    }

    // Current through all of one hub's servo ports. NaN if the hub didn't answer.
    private static double servoAmps(LynxModule hub) {
        try {
            return new LynxGetADCCommand(hub, LynxGetADCCommand.Channel.SERVO_CURRENT,
                    LynxGetADCCommand.Mode.ENGINEERING).sendReceive().getValue() / 1000.0; // mA to A
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (LynxNackException | RuntimeException e) {
            // Only a graph reading: never let it stop the robot.
        }
        return Double.NaN;
    }
}
