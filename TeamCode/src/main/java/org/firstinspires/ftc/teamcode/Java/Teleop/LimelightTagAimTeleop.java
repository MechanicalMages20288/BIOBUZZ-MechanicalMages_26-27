package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

/*
 * TAG-FIRST teleop (the base of RedTeleopLM3 / BlueTeleopLM3). Aim and speed come straight
 * from the hive cell's AprilTags, robot-relative. Odometry is the backup: it runs the whole time and
 * every tag reading relocalizes it (see OdometryAimTeleop, which also has the controls).
 *
 * HOW THE TAGS ARE USED (each new Limelight frame)
 *   1. Find our hive's tags (red 30-37, blue 38-45). Each cell has 4 tags; pick the cell with the
 *      most tags in view (closest if tied). Only a raised cell shows its tags.
 *   2. For each of that cell's tags, the Limelight solves the tag's 3D position relative to the
 *      camera from the tag's shape (its 4 corners and known size, 3.25 in). Average them.
 *   3. Move that point from the camera to the robot center using the camera mount (3 in behind
 *      center, 3.5 in left, pitched up 45 deg, facing backward like the shooter).
 *   4. From that: DISTANCE (robot center to the cell, flat on the floor) and BEARING (how far the
 *      cell is off the shooter's straight-back line).
 *
 * AIM (gamepad 1, tap A): one tap = one lock-on (LockOnAim), shooter AIM_OFFSET_DEG left of the cell.
 *   No tags in view: odometry turns it toward the cell. As soon as the tags show up, they take over
 *   and finish the lock. If it gets there and still sees no tags, it waits TAG_WAIT_SECONDS for
 *   them, then locks on odometry. Gamepad 2 rumbles when it's locked and the
 *   flywheel is at speed (AimTeleopLM1).
 * SPEED (gamepad 2 Y toggles auto/manual): from the tag distance. Tags lost: keeps the last one for
 *   SPEED_HOLD_SECONDS, then runs at NO_TAG_IDLE_TPS until tags are seen again.
 *
 * CHECK BEFORE USE: put the robot with the shooter pointing straight at a raised cell. "Bearing"
 * should read ~0 and "Distance" should match a tape measure (robot center to the cell). If the
 * bearing has the wrong sign (turning makes it worse), flip BEARING_SIGN.
 */
@Config
public abstract class LimelightTagAimTeleop extends OdometryAimTeleop {

    // Steer by a tag picture at most this old (seconds); otherwise steer by odometry.
    public static double AIM_MAX_AGE_SECONDS = 0.25;
    // On target by odometry, no tags yet: wait this long for them before locking anyway.
    public static double TAG_WAIT_SECONDS = 0.3;

    // Flywheel speed (ticks/s) while no tags are seen, even when aiming or shooting.
    public static int NO_TAG_IDLE_TPS = 1340;
    // Tags lost: keep the last distance for the flywheel speed this long (seconds).
    public static double SPEED_HOLD_SECONDS = 4;
    // Ignore frames older than this (ms), and tags farther than this (in).
    public static double MAX_STALENESS_MS = 100;
    public static double MAX_TAG_DISTANCE_IN = 130;
    // Added to the measured distance (tags sit on the cell's faces, not its middle).
    public static double DISTANCE_TRIM_IN = 0;
    // Flip if the bearing comes out backwards on the robot.
    public static double BEARING_SIGN = 1;

    private Limelight3A limelight;

    // Latest good tag measurement.
    private boolean haveTag = false;
    private double tagTime = 0;         // when its picture was taken
    private double tagTargetHeading = 0; // Pinpoint heading that points the shooter at the cell
    private double distanceIn = 0;
    private double bearingDeg = 0; // + = cell is to the shooter's left (counterclockwise)
    private int tagCount = 0;
    private String cellName = "none";

    @Override
    public void init() {
        super.init(); // also starts the Limelight
        limelight = hardwareMap.tryGet(Limelight3A.class, LimelightPositionLM1.LIMELIGHT_NAME);
    }

    // Odometry (relocalized by the tags), then the direct tag measurement.
    @Override
    protected void updatePose() {
        super.updatePose();
        readCellTags();
    }

    private double tagAge() {
        return haveTag ? now() - tagTime : Double.POSITIVE_INFINITY;
    }

    protected boolean tagsFresh() {
        return tagAge() <= AIM_MAX_AGE_SECONDS;
    }

    @Override
    protected double aimError(Pose pose) {
        if (!tagsFresh()) {
            return super.aimError(pose); // odometry
        }
        // Where the tags said to point, minus the turning done since that picture was taken.
        return wrap(tagTargetHeading + Math.toRadians(AIM_OFFSET_DEG) - rawHeading());
    }

    @Override
    protected double settleSeconds() {
        return tagsFresh() || !limelightConnected() ? super.settleSeconds() : TAG_WAIT_SECONDS;
    }

    @Override
    protected double speedDistance(Pose current) {
        return tagAge() <= SPEED_HOLD_SECONDS ? distanceIn : super.speedDistance(current); // (see idling())
    }

    // Last distance measured from the tags.
    protected double tagDistance() {
        return distanceIn;
    }

    // No tags lately (manual speed ignores this). TeleopLM3 overrides these three.
    protected boolean idling() {
        return autoSpeed && tagAge() > SPEED_HOLD_SECONDS;
    }

    protected int idleSpeed() {
        return NO_TAG_IDLE_TPS;
    }

    // What the auto speed's distance comes from, for telemetry.
    protected String speedSource() {
        return "tags";
    }

    protected String idleReason() {
        return "NO TAGS";
    }

    @Override
    protected int flywheelTarget() {
        return idling() ? idleSpeed() : super.flywheelTarget();
    }

    /*
     * Reads the newest Limelight frame. If our hive's tags are in it, updates the tag measurement.
     * Otherwise leaves the last one alone.
     */
    private void readCellTags() {
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            return;
        }
        boolean red = alliance() == FieldLM1.Alliance.RED;
        // Red: far cell 30-33, audience cell 34-37. Blue: audience 38-41, far 42-45.
        int firstA = red ? 30 : 38, firstB = red ? 34 : 42;
        double[] sumS = new double[2], sumR = new double[2];
        int[] count = new int[2];
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            int cell = (id >= firstA && id <= firstA + 3) ? 0 : (id >= firstB && id <= firstB + 3) ? 1 : -1;
            if (cell < 0) {
                continue;
            }
            // Camera space: x right, y down, z out of the lens (inches).
            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            double pitch = Math.toRadians(LimelightPositionLM1.CAMERA_PITCH_DEG);
            // Robot frame looking out the shooter (back): s = straight back, r = shooter's right.
            // Camera faces back, pitched up; it sits -CAMERA_FORWARD_IN toward the back and
            // -CAMERA_RIGHT_IN to the robot's left (= the shooter's right).
            double s = -LimelightPositionLM1.CAMERA_FORWARD_IN + p.z * Math.cos(pitch) + p.y * Math.sin(pitch);
            double r = -LimelightPositionLM1.CAMERA_RIGHT_IN + p.x;
            if (Math.hypot(s, r) > MAX_TAG_DISTANCE_IN) {
                continue;
            }
            sumS[cell] += s;
            sumR[cell] += r;
            count[cell]++;
        }
        int best = -1;
        for (int c = 0; c < 2; c++) {
            if (count[c] == 0) continue;
            if (best < 0 || count[c] > count[best]
                    || (count[c] == count[best]
                    && Math.hypot(sumS[c], sumR[c]) / count[c] < Math.hypot(sumS[best], sumR[best]) / count[best])) {
                best = c;
            }
        }
        if (best < 0) {
            return;
        }
        double s = sumS[best] / count[best];
        double r = sumR[best] / count[best];
        distanceIn = Math.hypot(s, r) + DISTANCE_TRIM_IN;
        // Cell to the shooter's right (r > 0) = clockwise = negative bearing.
        bearingDeg = BEARING_SIGN * Math.toDegrees(Math.atan2(-r, s));
        tagTime = now() - (result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency()
                + EXTRA_LATENCY_MS) / 1000;
        tagTargetHeading = rawHeadingAt(tagTime) + Math.toRadians(bearingDeg);
        tagCount = count[best];
        boolean far = red ? best == 0 : best == 1;
        cellName = far ? "far-side cell" : "audience-side cell";
        haveTag = true;
    }

    @Override
    protected void extraTelemetry() {
        super.extraTelemetry();
        telemetry.addLine();
        telemetry.addData("Aiming by", tagsFresh() ? "TAGS"
                : limelightConnected() ? "ODOMETRY (no hive tags in view)" : "ODOMETRY (LIMELIGHT NOT CONNECTED)");
        telemetry.addData("Speed from", idling() ? idleReason() + ", " + idleSpeed() + " ticks/s"
                : autoSpeed ? speedSource() : "manual");
        if (haveTag) {
            telemetry.addData("Tags", "%s, %d tag(s), %.2f s ago", cellName, tagCount, tagAge());
            telemetry.addData("Distance", "%.1f in (robot center to cell)", distanceIn);
            telemetry.addData("Bearing", "%.1f deg (0 = shooter points straight at it, + = to its left)", bearingDeg);
        }
    }

    @Override
    protected void addGraphs(TelemetryPacket packet) {
        super.addGraphs(packet);
        packet.put("Tag distance in", distanceIn);
        packet.put("Tag bearing deg", bearingDeg);
        packet.put("Tag age s", haveTag ? tagAge() : -1);
    }
}
