package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Java.Field.LimelightFieldLocalizer;

import java.util.ArrayDeque;

/*
 * ODOMETRY teleop, relocalized by the Limelight (part of RedTeleopLM3 / BlueTeleopLM3).
 * Same controls as the LM2 teleops except the aim.
 *
 * POSITION: aiming and the auto flywheel speed always use the Pinpoint odometry. Each new
 *   Limelight tag reading moves the odometry position onto the Limelight's. A reading is a little
 *   old by the time it gets here, so it's matched with where the odometry was when the picture was
 *   taken, then the motion since then is added back. The correction is kept in code: the Pinpoint
 *   itself is never rewritten, so no motion is lost.
 *   Skipped readings: tags too far, turning too fast (blurry), or one frame that jumps far away.
 *
 * AIM (gamepad 1 A): one tap = one alignment (see LockOnAim). It turns to the goal, corrects itself
 *   until it's stopped on target, then gives control back. It works with no tags in view. Tapping
 *   again starts a new alignment; it never turns it off. You can keep driving with the left stick;
 *   the right stick cancels it.
 */
@Config
public abstract class OdometryAimTeleop extends AimTeleopLM1 {

    // Skip tag readings while turning faster than this.
    public static double MAX_TURN_RATE_DEG_S = 120;
    // Skip a reading this far from the current position, if another one was used in the last
    // JUMP_WINDOW_SECONDS. After that it's believed (the odometry must be what's wrong).
    public static double JUMP_REJECT_IN = 18;
    public static double JUMP_REJECT_DEG = 30;
    public static double JUMP_WINDOW_SECONDS = 0.3;
    // Extra delay (ms) on top of what the Limelight reports.
    public static double EXTRA_LATENCY_MS = 0;
    // The right stick can't cancel the aim this soon after the tap (it may still be springing back).
    public static double CANCEL_GRACE_SECONDS = 0.3;

    private static final double HISTORY_SECONDS = 0.6;
    private static final double RATE_WINDOW_SECONDS = 0.03;

    private LimelightFieldLocalizer limelight;

    // Raw Pinpoint positions {time, x, y, heading}, oldest first.
    private final ArrayDeque<double[]> history = new ArrayDeque<>();
    private double[] raw = {0, 0, 0, 0};
    private double turnRate = 0; // rad/s, counterclockwise-positive

    // Field position = raw position turned by fixHeading, then moved by (fixX, fixY).
    private double fixX = 0, fixY = 0, fixHeading = 0;

    private Pose lastReading = null;
    private boolean hasFix = false;
    private final ElapsedTime sinceFix = new ElapsedTime();
    private String status = "no tags seen yet";
    private int usedCount = 0, skippedCount = 0;

    private final LockOnAim lock = new LockOnAim();
    private final ElapsedTime sinceTap = new ElapsedTime();
    private Pose aimCell = null;

    protected static double now() {
        return System.nanoTime() / 1e9;
    }

    // ---------- Position ----------

    @Override
    public void init() {
        super.init();
        limelight = new LimelightFieldLocalizer(hardwareMap);
    }

    @Override
    public void init_loop() {
        updatePose();
        if (!freshFix()) {
            setRobotPose(startPose);
        }
        Pose p = currentPose();
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Limelight", "%s, pipeline %s",
                limelight.isConnected() ? "connected" : "NOT CONNECTED",
                limelight.pipelineUploaded() ? "uploaded" : "not uploaded (using saved)");
        telemetry.addData("Position", "x %.1f, y %.1f, heading %.0f deg  (%s)", p.x(), p.y(),
                Math.toDegrees(p.heading()), freshFix() ? "from Limelight" : poseSource);
        telemetry.update();
    }

    @Override
    public void start() {
        Pose tagPose = freshFix() ? currentPose() : null;
        super.start(); // sets the start position
        if (tagPose != null) {
            setRobotPose(tagPose);
        }
    }

    // The tags have set the position at least once.
    protected boolean everRelocalized() {
        return hasFix;
    }

    private boolean freshFix() {
        return hasFix && sinceFix.seconds() <= 0.5;
    }

    @Override
    protected void updatePose() {
        localizer.update();
        Pose p = localizer.pose();
        // A bad Pinpoint read is skipped: keep the last position.
        if (!Double.isNaN(p.x() + p.y() + p.heading())) {
            raw = new double[]{now(), p.x(), p.y(), p.heading()};
            updateTurnRate();
            history.addLast(raw);
            while (raw[0] - history.peekFirst()[0] > HISTORY_SECONDS) {
                history.removeFirst();
            }
        }
        readTags();
    }

    private void updateTurnRate() {
        double[] old = null;
        for (double[] h : history) {
            if (raw[0] - h[0] < RATE_WINDOW_SECONDS) break;
            old = h;
        }
        turnRate = old == null ? 0 : wrap(raw[3] - old[3]) / (raw[0] - old[0]);
    }

    private void readTags() {
        Pose reading = limelight.readPose();
        if (reading == null) {
            status = limelight.tagCount() == 0 ? "no tags in view" : "old frame";
            return;
        }
        // The same frame comes back every loop until a new one arrives: only use new ones.
        if (lastReading != null && reading.x() == lastReading.x() && reading.y() == lastReading.y()
                && reading.heading() == lastReading.heading()) {
            return;
        }
        lastReading = reading;
        if (limelight.tagDistanceIn() > LimelightFieldLocalizer.MAX_TAG_DISTANCE_IN) {
            skip(String.format("tags too far (%.0f in)", limelight.tagDistanceIn()));
            return;
        }
        if (Math.abs(Math.toDegrees(turnRate)) > MAX_TURN_RATE_DEG_S) {
            skip("turning too fast");
            return;
        }
        double[] then = rawAt(now() - (limelight.ageMs() + EXTRA_LATENCY_MS) / 1000);
        Pose expected = toField(then);
        if (hasFix && sinceFix.seconds() < JUMP_WINDOW_SECONDS) {
            double jumpIn = expected.distance(reading);
            double jumpDeg = Math.abs(Math.toDegrees(wrap(reading.heading() - expected.heading())));
            if (jumpIn > JUMP_REJECT_IN || jumpDeg > JUMP_REJECT_DEG) {
                skip(String.format("jumped %.0f in / %.0f deg", jumpIn, jumpDeg));
                return;
            }
        }
        relocalize(reading, then);
        hasFix = true;
        sinceFix.reset();
        usedCount++;
        status = "relocalized";
    }

    private void skip(String reason) {
        skippedCount++;
        status = "skipped: " + reason;
    }

    // Raw Pinpoint position at a past time, between the two nearest saved ones.
    private double[] rawAt(double time) {
        double[] before = null;
        for (double[] h : history) {
            if (h[0] >= time) {
                if (before == null) return h;
                double f = (time - before[0]) / (h[0] - before[0]);
                return new double[]{time, before[1] + f * (h[1] - before[1]), before[2] + f * (h[2] - before[2]),
                        before[3] + f * wrap(h[3] - before[3])};
            }
            before = h;
        }
        return raw;
    }

    // Makes the field position at raw position `r` equal `pose`.
    private void relocalize(Pose pose, double[] r) {
        fixHeading = wrap(pose.heading() - r[3]);
        double cos = Math.cos(fixHeading), sin = Math.sin(fixHeading);
        fixX = pose.x() - (cos * r[1] - sin * r[2]);
        fixY = pose.y() - (sin * r[1] + cos * r[2]);
    }

    private Pose toField(double[] r) {
        double cos = Math.cos(fixHeading), sin = Math.sin(fixHeading);
        return new Pose(fixX + cos * r[1] - sin * r[2], fixY + sin * r[1] + cos * r[2], wrap(r[3] + fixHeading));
    }

    @Override
    protected Pose currentPose() {
        return toField(raw);
    }

    @Override
    protected void setRobotPose(Pose pose) {
        relocalize(pose, raw);
    }

    // ---------- Aim ----------

    @Override
    protected void onAimTap() {
        aimCell = chooseCell(currentPose()); // stays on this cell for the whole alignment
        aiming = true;
        aligned = false;
        sinceTap.reset();
        lock.start(now());
    }

    @Override
    protected double turnCommand(double forward, double strafe, double driverTurn) {
        Pose pose = currentPose();
        activeCell = lock.active() ? aimCell : chooseCell(pose);
        headingErrorRad = aimError(pose);

        if (lock.active() && Math.abs(driverTurn) > STICK_CANCEL && sinceTap.seconds() > CANCEL_GRACE_SECONDS) {
            lock.cancel();
        }
        if (lock.active()) {
            double turn = lock.update(headingErrorRad, turnRate, now(), settleSeconds());
            aiming = lock.active();
            aligned = lock.state() == LockOnAim.State.LOCKED;
            return -turn; // a positive turn command is clockwise
        }
        aiming = false;
        return Math.abs(driverTurn) < TURN_DEADBAND ? 0 : driverTurn;
    }

    /*
     * How far the robot still has to turn (radians, counterclockwise-positive) so its BACK (shooter)
     * points at activeCell, plus the shooter tilt offset. LimelightTagAimTeleop uses the tags here.
     */
    protected double aimError(Pose pose) {
        double target = Math.atan2(activeCell.y() - pose.y(), activeCell.x() - pose.x())
                + Math.PI + Math.toRadians(AIM_OFFSET_DEG);
        return wrap(target - pose.heading());
    }

    // How long it must stay stopped on target to count as locked.
    protected double settleSeconds() {
        return LockOnAim.SETTLE_SECONDS;
    }

    // Pinpoint heading now, and at a past time. Only good for comparing with each other.
    protected double rawHeading() {
        return raw[3];
    }

    protected double rawHeadingAt(double time) {
        return rawAt(time)[3];
    }

    // Raw Pinpoint position {x, y, heading} at a past time (or the newest one).
    protected double[] rawPoseAt(double time) {
        double[] r = rawAt(time);
        return new double[]{r[1], r[2], r[3]};
    }

    // Field heading minus raw Pinpoint heading.
    protected double fieldTurn() {
        return fixHeading;
    }

    // Turning speed, rad/s, counterclockwise-positive.
    protected double turnRate() {
        return turnRate;
    }

    protected String lockStatus() {
        return lock.state().toString();
    }

    protected boolean limelightConnected() {
        return limelight.isConnected();
    }

    // ---------- Telemetry ----------

    @Override
    protected void extraTelemetry() {
        telemetry.addLine();
        telemetry.addData("Lock-on", lockStatus());
        telemetry.addData("Position source", hasFix
                ? String.format("ODOMETRY, relocalized %.1f s ago", sinceFix.seconds())
                : "ODOMETRY, no tags seen yet");
        telemetry.addData("Limelight", "%s  (%d tags, %.0f in, %.0f ms old)", status,
                limelight.tagCount(), limelight.tagDistanceIn(), limelight.ageMs());
        telemetry.addData("Limelight readings", "%d used, %d skipped", usedCount, skippedCount);
    }

    @Override
    protected void addGraphs(TelemetryPacket packet) {
        super.addGraphs(packet);
        packet.put("Turn rate deg/s", Math.toDegrees(turnRate));
        packet.put("Limelight readings used", usedCount);
        packet.put("Limelight readings skipped", skippedCount);
    }

    @Override
    public void stop() {
        super.stop();
        limelight.stop();
    }

    protected static double wrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
