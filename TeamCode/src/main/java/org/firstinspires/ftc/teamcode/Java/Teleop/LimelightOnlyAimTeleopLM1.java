package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Java.Field.LimelightFieldLocalizer;

/*
 * Shared code for RedTeleopLM2 / BlueTeleopLM2 (the main teleop).
 *
 * Same controls and features as the other LM1 teleops (tap-A auto-aim, X cell override, auto
 * flywheel speed, fire feedforward).
 *
 * POSITION
 *   - The Pinpoint odometry runs the whole time.
 *   - Every NEW Limelight reading that passes the checks below RELOCALIZES the odometry: the
 *     odometry position is set straight to the Limelight's (no blending).
 *   - In between tag sightings the odometry carries the position, so the auto flywheel speed
 *     always has a distance to work from (it falls back to odometry when no tags are seen).
 *
 * AUTO-AIM (tap A) still only steers by the Limelight: it needs a tag reading from the last
 * AIM_MAX_AGE_SECONDS (0.5 s). If the tags are lost for longer mid-turn, the turn stops.
 *
 * Readings are rejected if the tags are too far away, or if one frame jumps far from the last
 * good Limelight reading (a bad frame).
 */
public abstract class LimelightOnlyAimTeleopLM1 extends AimTeleopLM1 {

    // Auto-aim only steers by a Limelight reading at most this old (seconds).
    public static double AIM_MAX_AGE_SECONDS = 0.5;

    // Tags lost: keep the flywheel speed from the last tag position for this long (seconds),
    // then fall back to the odometry position.
    public static double SPEED_HOLD_SECONDS = 4;

    // Reject a single reading that jumps this far from the last good one (within JUMP_WINDOW).
    public static double JUMP_REJECT_IN = 18;
    public static double JUMP_REJECT_DEG = 30;
    public static double JUMP_WINDOW_SECONDS = 0.3;

    private LimelightFieldLocalizer limelight;
    private Pose lastGood = null;      // last accepted Limelight reading
    private Pose lastReading = null;   // last reading seen (to skip repeats of the same frame)
    private final ElapsedTime sinceGood = new ElapsedTime();
    private String status = "no tags seen yet";
    private int usedCount = 0;
    private int rejectedCount = 0;

    // Odometry (Pinpoint) is used here: it carries the position between tag sightings.
    @Override
    protected boolean usePinpoint() {
        return true;
    }

    @Override
    public void init() {
        super.init();
        limelight = new LimelightFieldLocalizer(hardwareMap);
    }

    @Override
    public void init_loop() {
        updatePose();
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Limelight", "%s, pipeline %s",
                limelight.isConnected() ? "connected" : "NOT CONNECTED",
                limelight.pipelineUploaded() ? "uploaded" : "not uploaded (using saved)");
        Pose p = currentPose();
        telemetry.addData("Position", "x %.1f, y %.1f, heading %.0f deg  (%s)", p.x(), p.y(),
                Math.toDegrees(p.heading()), lastGood != null ? "from Limelight" : "start spot, no tags yet");
        telemetry.update();
    }

    @Override
    public void start() {
        super.start();
        // AimTeleopLM1 set the start spot; if the Limelight already sees tags, use that instead.
        if (lastGood != null && sinceGood.seconds() <= AIM_MAX_AGE_SECONDS) {
            localizer.setPose(lastGood);
        }
    }

    @Override
    protected void updatePose() {
        localizer.update();

        Pose reading = limelight.readPose();
        if (reading == null) {
            status = limelight.tagCount() == 0 ? "no tags in view" : "old frame";
            return;
        }
        // The same Limelight frame comes back every loop until a new one arrives: only use new ones.
        if (lastReading != null && reading.x() == lastReading.x() && reading.y() == lastReading.y()
                && reading.heading() == lastReading.heading()) {
            return;
        }
        lastReading = reading;
        if (limelight.tagDistanceIn() > LimelightFieldLocalizer.MAX_TAG_DISTANCE_IN) {
            reject(String.format("tags too far (%.0f in)", limelight.tagDistanceIn()));
            return;
        }
        if (lastGood != null && sinceGood.seconds() < JUMP_WINDOW_SECONDS) {
            double jumpIn = lastGood.distance(reading);
            double jumpDeg = Math.abs(Math.toDegrees(wrap(reading.heading() - lastGood.heading())));
            if (jumpIn > JUMP_REJECT_IN || jumpDeg > JUMP_REJECT_DEG) {
                reject(String.format("jumped %.0f in / %.0f deg", jumpIn, jumpDeg));
                return;
            }
        }
        lastGood = reading;
        sinceGood.reset();
        usedCount++;
        status = "tracking";
        // Relocalize: odometry jumps straight to the Limelight's position.
        localizer.setPose(reading);
    }

    private void reject(String reason) {
        rejectedCount++;
        status = "ignored: " + reason;
    }

    // Always the odometry position (kept relocalized by the Limelight).
    @Override
    protected Pose currentPose() {
        return localizer.pose();
    }

    // Speed from the last tag position if a tag was seen in the last SPEED_HOLD_SECONDS.
    @Override
    protected Pose speedPose() {
        if (lastGood != null && sinceGood.seconds() <= SPEED_HOLD_SECONDS) {
            return lastGood;
        }
        return currentPose();
    }

    // Aim only with a fresh Limelight reading.
    @Override
    protected boolean poseGoodForAiming() {
        return lastGood != null && sinceGood.seconds() <= AIM_MAX_AGE_SECONDS;
    }

    @Override
    protected void addGraphs(TelemetryPacket packet) {
        super.addGraphs(packet);
        packet.put("Limelight tags", limelight.tagCount());
        packet.put("Limelight tag distance in", limelight.tagDistanceIn());
        packet.put("Limelight readings used", usedCount);
        packet.put("Limelight readings ignored", rejectedCount);
        if (lastGood != null) {
            packet.put("Limelight seconds since tags", sinceGood.seconds());
        }
    }

    @Override
    protected void extraTelemetry() {
        telemetry.addLine();
        String source;
        if (lastGood == null) {
            source = "ODOMETRY ONLY - no tags seen yet (aim needs tags; speed uses odometry)";
        } else if (sinceGood.seconds() <= AIM_MAX_AGE_SECONDS) {
            source = "LIMELIGHT (odometry relocalized)";
        } else {
            source = String.format("ODOMETRY - last tags %.1f s ago (aim needs tags; speed uses odometry)",
                    sinceGood.seconds());
        }
        telemetry.addData("Position source", source);
        telemetry.addData("Limelight", "%s  (%d tag%s, %.0f in)", status,
                limelight.tagCount(), limelight.tagCount() == 1 ? "" : "s", limelight.tagDistanceIn());
        telemetry.addData("Limelight readings", "%d used, %d ignored", usedCount, rejectedCount);
    }

    @Override
    public void stop() {
        super.stop();
        limelight.stop();
    }

    private static double wrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
