package org.firstinspires.ftc.teamcode.Java.Dashboard;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;
import org.firstinspires.ftc.teamcode.Java.Shooter.HybridFlywheel;
import org.firstinspires.ftc.teamcode.Java.Shooter.LauncherVoltageComp;
import org.firstinspires.ftc.teamcode.Java.Telemetry.LiveGraphs;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;

/*
 * Everything the teleops and autos graph on FTC Dashboard (http://192.168.43.1:8080/dash).
 *
 * Each loop: begin(), add values to the packet it returns, then send(packet).
 *
 * CURRENT AND BATTERY: each reading is its own request to the hub (a few ms), so only ONE is taken
 * per loop, taking turns. The launcher and the battery are read every 4th loop because they change
 * fastest; the other motors, hub totals and servos share the rest (each about every 20 loops). Between
 * turns the last reading is repeated, so the lines look like small steps. While readNow() is used
 * (ball counting), those turns only come every 3rd loop, to make up for the extra reading.
 */
@Config
public class RobotGraphs {

    // false = nothing is read or sent.
    public static boolean ENABLED = true;
    // false = skip the current and battery readings (fastest loops), keep everything else.
    public static boolean READ_CURRENT = true;

    private static final String[] MOTORS =
            {"launcher", "transfer", "intake", "leftFrontDrive", "rightFrontDrive", "leftBackDrive", "rightBackDrive"};
    private static final double RPM = 60.0 / 28.0; // launcher ticks/s to RPM (28 ticks per turn)
    private static final int TRAIL_POINTS = 60;

    private final DcMotorEx[] motors = new DcMotorEx[MOTORS.length];
    private final double[] amps = new double[MOTORS.length];
    private final double[] peakAmps = new double[MOTORS.length];
    private final List<LynxModule> hubs;
    private final double[] hubAmps;
    private final double[] servoAmps; // all of one hub's servo ports together (it can't split them)
    private double batteryV = Double.NaN;
    private double lowestBatteryV = Double.NaN;

    // true = no current or battery readings this loop, so the loop is as fast as possible (while shooting).
    public boolean skipReadings = false;

    private int turn = 0;
    private int nextOther = 0;
    private int readNowLoops = 0;
    private boolean readNowUsed = false;
    private long lastLoopNs = 0;
    private long lastTrailNs = 0;
    private final Deque<Pose> trail = new ArrayDeque<>();

    public RobotGraphs(HardwareMap hardwareMap) {
        for (int i = 0; i < MOTORS.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, MOTORS[i]);
        }
        hubs = new ArrayList<>(hardwareMap.getAll(LynxModule.class));
        hubAmps = new double[hubs.size()];
        servoAmps = new double[hubs.size()];
    }

    // Starts this loop's packet with loop time, currents and battery.
    public TelemetryPacket begin() {
        TelemetryPacket packet = new TelemetryPacket(false);
        if (!ENABLED) {
            return packet;
        }
        long now = System.nanoTime();
        if (lastLoopNs != 0) {
            packet.put("Loop ms", (now - lastLoopNs) / 1e6);
        }
        lastLoopNs = now;

        if (READ_CURRENT) {
            if (!skipReadings && (!readNowUsed || readNowLoops++ % 3 == 0)) {
                takeOneReading();
            }
            readNowUsed = false;
            double total = 0;
            for (int i = 0; i < MOTORS.length; i++) {
                packet.put("Amps " + MOTORS[i], amps[i]);
                packet.put("Amps peak " + MOTORS[i], peakAmps[i]);
                total += amps[i];
            }
            packet.put("Amps all motors", total);
            for (int i = 0; i < hubAmps.length; i++) {
                packet.put("Amps hub " + (i + 1), hubAmps[i]);
                packet.put("Amps servos hub " + (i + 1), servoAmps[i]);
            }
            if (!Double.isNaN(batteryV)) {
                packet.put("Battery V", batteryV);
                packet.put("Battery V lowest", lowestBatteryV);
            }
        }
        return packet;
    }

    // Flywheel speeds, power and control mode. target/commanded/actual in ticks/s.
    public void addFlywheel(TelemetryPacket packet, double target, double commanded, double actual,
                            boolean firing, HybridFlywheel control, LauncherVoltageComp voltageComp) {
        packet.put("Flywheel Target RPM", target * RPM);
        packet.put("Flywheel Commanded RPM", commanded * RPM);
        packet.put("Flywheel Actual RPM", actual * RPM);
        packet.put("Flywheel Error RPM", (target - actual) * RPM);
        // With the PIDF it's worked out, because the hub doesn't report its real output.
        double power = HybridFlywheel.BANG_BANG ? control.power() : (voltageComp.f() * commanded + LauncherVoltageComp.P * (commanded - actual)) / 32767;
        packet.put("Flywheel Power % (est)", 100 * Math.max(-1, Math.min(1, power)));
        packet.put("Flywheel Mode (0 off 1 full 2 pidf 3 coast 4 hold)", control.mode().ordinal());
        packet.put("Flywheel F", voltageComp.f());
        packet.put("Firing (0/1000)", firing ? 1000 : 0);
    }

    // Robot position: numbers to graph, plus the robot and its trail on the Field view.
    public void addPose(TelemetryPacket packet, Pose pose) {
        if (pose == null) {
            return;
        }
        packet.put("Pose x in", pose.x());
        packet.put("Pose y in", pose.y());
        packet.put("Pose heading deg", Math.toDegrees(pose.heading()));

        long now = System.nanoTime();
        if (now - lastTrailNs > 100_000_000L) {
            lastTrailNs = now;
            trail.addLast(pose);
            if (trail.size() > TRAIL_POINTS) {
                trail.removeFirst();
            }
        }
        drawField(packet.fieldOverlay(), pose);
    }

    public void send(TelemetryPacket packet) {
        if (ENABLED) {
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    // Order: launcher, battery, A, B, launcher, battery, C, D... (A, B, C... = other motors, hubs).
    private void takeOneReading() {
        int phase = turn++ % 4;
        if (phase == 0) {
            readMotor(0);
        } else if (phase == 1) {
            readBattery();
        } else {
            int slot = 1 + nextOther;
            nextOther = (nextOther + 1) % (MOTORS.length - 1 + 2 * hubs.size());
            if (slot < MOTORS.length) {
                readMotor(slot);
            } else if (slot < MOTORS.length + hubs.size()) {
                int hub = slot - MOTORS.length;
                hubAmps[hub] = hubs.get(hub).getCurrent(CurrentUnit.AMPS);
            } else {
                int hub = slot - MOTORS.length - hubs.size();
                double amps = LiveGraphs.servoAmps(hubs.get(hub));
                if (!Double.isNaN(amps)) { // NaN = the hub didn't answer
                    servoAmps[hub] = amps;
                }
            }
        }
    }

    // Reads one motor's current right now, in amps (0 if there's no such motor).
    public double readNow(String motor) {
        for (int i = 0; i < MOTORS.length; i++) {
            if (MOTORS[i].equals(motor)) {
                readMotor(i);
                readNowUsed = true;
                return amps[i];
            }
        }
        return 0;
    }

    private void readMotor(int i) {
        if (motors[i] != null) {
            amps[i] = motors[i].getCurrent(CurrentUnit.AMPS);
            peakAmps[i] = Math.max(peakAmps[i], amps[i]);
        }
    }

    private void readBattery() {
        if (hubs.isEmpty()) {
            return;
        }
        double v = hubs.get(0).getInputVoltage(VoltageUnit.VOLTS);
        if (v > 1) { // 0 means the reading failed
            batteryV = v;
            lowestBatteryV = Double.isNaN(lowestBatteryV) ? v : Math.min(lowestBatteryV, v);
        }
    }

    /*
     * Our field frame is x right (red wall 0 to blue wall 144), y up (audience 0 to far side 144).
     * The Dashboard's is x up, y left, with (0, 0) in the middle, so points go through dx() / dy().
     */
    private static double dx(double y) {
        return y - FieldLM1.CENTER;
    }

    private static double dy(double x) {
        return FieldLM1.CENTER - x;
    }

    private void drawField(Canvas c, Pose pose) {
        double size = FieldLM1.FIELD_SIZE;
        c.setStrokeWidth(1).setStroke("#CCCCCC");
        for (int i = 1; i < 6; i++) {
            double t = i * size / 6;
            line(c, t, 0, t, size);
            line(c, 0, t, size, t);
        }
        c.setStroke("#888888");
        line(c, 0, 0, size, 0);
        line(c, 0, size, size, size);
        c.setStrokeWidth(3).setStroke("#C0392B");
        line(c, 0, 0, 0, size);
        c.setStroke("#2563EB");
        line(c, size, 0, size, size);

        c.setFill("#C0392B");
        dot(c, FieldLM1.RED_AUDIENCE_CELL, 3);
        dot(c, FieldLM1.RED_FAR_CELL, 3);
        c.setFill("#2563EB");
        dot(c, FieldLM1.BLUE_AUDIENCE_CELL, 3);
        dot(c, FieldLM1.BLUE_FAR_CELL, 3);

        // Where the robot has been (last ~6 s).
        double[] xs = new double[trail.size()];
        double[] ys = new double[trail.size()];
        int i = 0;
        for (Pose p : trail) {
            xs[i] = dx(p.y());
            ys[i++] = dy(p.x());
        }
        c.setStrokeWidth(1).setStroke("#0F9D58").strokePolyline(xs, ys);

        // The robot (18 in square) with a line from its center out the front (intake side).
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double[][] corners = {{9, 9}, {9, -9}, {-9, -9}, {-9, 9}};
        double[] rx = new double[4], ry = new double[4];
        for (int k = 0; k < 4; k++) {
            double x = pose.x() + corners[k][0] * cos - corners[k][1] * sin;
            double y = pose.y() + corners[k][0] * sin + corners[k][1] * cos;
            rx[k] = dx(y);
            ry[k] = dy(x);
        }
        c.setStrokeWidth(2).setStroke("#111111").strokePolygon(rx, ry);
        line(c, pose.x(), pose.y(), pose.x() + 14 * cos, pose.y() + 14 * sin);
    }

    private static void line(Canvas c, double x1, double y1, double x2, double y2) {
        c.strokeLine(dx(y1), dy(x1), dx(y2), dy(x2));
    }

    private static void dot(Canvas c, Pose p, double radius) {
        c.fillCircle(dx(p.y()), dy(p.x()), radius);
    }
}
