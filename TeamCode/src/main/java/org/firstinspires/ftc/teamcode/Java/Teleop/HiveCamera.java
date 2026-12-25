package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/*
 * Turns Limelight pictures into tags for HiveTracker. Used by the LM3 teleop and the 2Tip autos.
 */
public class HiveCamera {

    private final Limelight3A limelight;
    private final boolean red;
    private double lastFrame = Double.NaN;
    private double age = 0;

    public HiveCamera(Limelight3A limelight, boolean red) {
        this.limelight = limelight;
        this.red = red;
    }

    // Our hive's tags in the newest picture. Empty if there's no new picture or none are in it.
    public List<HiveTracker.Tag> newTags() {
        List<HiveTracker.Tag> tags = new ArrayList<>();
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result == null || !result.isValid()
                || result.getStaleness() > LimelightTagAimTeleop.MAX_STALENESS_MS) {
            return tags;
        }
        // The same picture is returned until a new one comes: only use new ones.
        double frame = result.getTimestamp() != 0 ? result.getTimestamp() : result.getControlHubTimeStampNanos();
        if (frame == lastFrame) {
            return tags;
        }
        lastFrame = frame;
        age = (result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency()
                + OdometryAimTeleop.EXTRA_LATENCY_MS) / 1000;

        double pitch = Math.toRadians(LimelightPositionLM1.CAMERA_PITCH_DEG);
        double cos = Math.cos(pitch), sin = Math.sin(pitch);
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (red ? (id < 30 || id > 37) : (id < 38 || id > 45)) {
                continue;
            }
            // Camera space (x right, y down, z out of the lens) to the robot, as in LimelightTagAimTeleop.
            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            double s = -LimelightPositionLM1.CAMERA_FORWARD_IN + p.z * cos + p.y * sin;
            double r = LimelightTagAimTeleop.BEARING_SIGN * (-LimelightPositionLM1.CAMERA_RIGHT_IN + p.x);
            double up = LimelightPositionLM1.CAMERA_UP_IN + p.z * sin - p.y * cos;
            // z near 0 = no real solution
            if (p.z > 1 && Math.hypot(s, r) <= LimelightTagAimTeleop.MAX_TAG_DISTANCE_IN) {
                tags.add(new HiveTracker.Tag(id, s, r, up));
            }
        }
        return tags;
    }

    // How long ago the last picture was taken (seconds, at the time newTags() returned it).
    public double age() {
        return age;
    }
}
