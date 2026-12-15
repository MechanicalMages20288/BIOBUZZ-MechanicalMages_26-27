package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;
import org.firstinspires.ftc.teamcode.Java.Field.PoseStorage;
import org.firstinspires.ftc.teamcode.Java.Dashboard.RobotGraphs;
import org.firstinspires.ftc.teamcode.Java.Shooter.HybridFlywheel;
import org.firstinspires.ftc.teamcode.Java.Shooter.FlywheelSpeedModel;
import org.firstinspires.ftc.teamcode.Java.Teleop.BasicTeleopLM1;
import org.firstinspires.ftc.teamcode.Java.Teleop.LimelightPositionLM1;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Java.Shooter.LauncherVoltageComp;

import java.util.ArrayList;
import java.util.List;

/*
 * Pedro Pathing auto for LM1. RedAutoLM1 and BlueAutoLM1 only say which alliance they are.
 *
 * ROUTE (written for RED; Blue is the same route rotated 180 degrees around the field center):
 *   1. Start against the audience wall, back (shooter) toward the hive.
 *   2. Shoot the preloads FROM THE START SPOT (turns in place so the back points at the
 *      audience-side cell) at a fixed SHOT_VELOCITY of 1560 ticks/s, with the same fire
 *      feedforward as the teleop (balls 2-4 get boosted).
 *   3. Drive into the corner (side close to the red wall, front into the audience wall),
 *      intake on, then back out and push in again INTAKE_PASSES times to grab wall balls.
 *   4. Back up the red side (paths 3 and 4, shooter first), then drive to the final shot
 *      spot (path 5, intake first). The intake keeps running to hold the balls.
 *   5. Turn in place so the BACK (shooter) points straight at the far-side cell, and shoot.
 *   6. Flower: drive to FLOWER_APPROACH, lower the flower servo, drive forward to
 *      FLOWER_INTAKE while intaking, back up FLOWER_BACK_UP_IN, raise the flower servo,
 *      return to the final shot spot and shoot again.
 *   7. Park: drive straight into the park zone at PARK.
 *
 * TAG CHECK AFTER THE PRELOADS (only the Tag autos: Red/BlueTagAutoLM1 and
 * Red/BlueTag2xFlowerAutoLM1; useTagCheck() = true): right after the first shot, the robot stays aimed and the
 * Limelight watches the tags of the cell it just shot into (red audience-side cell 34-37,
 * blue far-side cell 42-45). The camera faces backward, the same way as the shooter.
 *   - Tag gone (not seen for TAG_LOST_GRACE_SECONDS): leave right away on the route above.
 *   - Tag still visible for the whole TAG_WATCH_SECONDS (3 s): that cell is still facing us,
 *     so the route changes to: intake (step 3) -> back to START -> shoot that cell again ->
 *     up the red side to the top flower -> final shot spot, shoot the far-side cell -> park.
 *     Before the second start shot and before the top flower trip it checks the clock; if
 *     there isn't enough time left (RETURN_SHOT_SECONDS_NEEDED / FLOWER_TRIP_SECONDS_NEEDED)
 *     it skips straight to parking.
 *
 * HIVE CHECK AT THE FIRST FAR-SIDE SHOT (only Red/BlueHiveCheck2xFlowerAutoLM1;
 * useHiveCheck() = true): on arriving at the final shot spot the robot aims at the far-side
 * cell and the Limelight looks for that cell's tags (red far-side cell 30-33, blue
 * audience-side cell 38-41), the same test as FarWallTagAutoLM1 but with no wait after them.
 *   - Tags seen (cell tipped up toward us): shoot right away and carry on with the route above.
 *   - No tags within HIVE_CHECK_SECONDS: don't shoot. Turn around, drive down the lane between
 *     the two hives (MIDDLE_LANE_*), shoot the preload cell from START, then park up the side.
 *
 * FINAL PARK (every auto): when PARK_AT_SECONDS_LEFT (2 s) are left and the robot isn't already
 * parking, it drops whatever it is doing and drives straight to PARK.
 *
 * Positions are in the FieldLM1 frame (inches): x from the red wall (0) to the blue wall (144),
 * y from the audience side (0) to the far side (144), heading 0 = toward the blue wall, CCW
 * positive. ALL POSITIONS ARE FIRST GUESSES from the field drawing: test and adjust below.
 *
 * The robot's FRONT has the intake and its BACK has the shooter, so shots point the back at the
 * cell and intakes drive front first.
 */
public abstract class PedroAutoLM1 extends OpMode {

    protected abstract FieldLM1.Alliance alliance();

    // ---------- Route, RED side (x, y, heading in degrees) ----------
    /*
     * Route from the team's Pedro visualizer file (2026-11-11).
     * Start: front (intake) toward the audience wall, back (shooter) toward the hive, so the
     * heading is -90 (270). The visualizer file had 90, which would mean the INTAKE faces the
     * hive; -90 matches "shooter facing the goal".
     */
    public static double[] START = {58, 12, -90};
    /*
     * Garden start (startAtGarden() autos): right next to the garden, from the team's path
     * (26.8012, 12.3805, 90) -> (27.2829, 17.8019, 47). Those headings point the SHOOTER, ours
     * point the intake, so they're 180 deg off here. Drives the few inches to GARDEN_SHOT while
     * turning, shoots the preloads there (the shot fine-tunes the aim), then the garden intake.
     */
    public static double[] GARDEN_START = {26.8012, 12.3805, -90};
    public static double[] GARDEN_SHOT = {27.2829, 17.8019, -133};
    /*
     * Corner intake. x = 10 pushes the robot's side about 2 in into the red wall (robot is 24 in
     * wide). Pushes go to y = 8, a few inches past where the front meets the audience wall
     * (center y = 12), so the intake presses into the balls; each push gives up after
     * PUSH_TIMEOUT once the wall stops it.
     */
    // Path 1: line up above the corner, facing the audience wall (front first).
    public static double[] GARDEN_APPROACH = {8, 24, -90};
    // Path 2: push into the corner, front (intake) first.
    public static double[] GARDEN_INTAKE = {8, 8, -90};
    // Back out to here between pushes, then push in again.
    public static double[] GARDEN_BACK_OUT = {10, 20, -90};
    public static int INTAKE_PASSES = 2;          // total pushes into the corner (1 + 2 more)
    public static double PUSH_TIMEOUT = 0.85;     // seconds per push / back-out

    // Path 3: back out of the garden up the red side, shooter (back) first.
    public static double[] POINT_3 = {26.1485, 63.593, -102.4396};
    // Path 4: keep going up the red side, shooter first.
    public static double[] POINT_4 = {27.3506, 117.0332, -91.2886};
    // Path 5: to the final shot spot = the START mirrored to the far side (y -> 144 - y, heading
    // flipped): front toward the far wall, shooter toward the hive.
    // 1 in closer to the far-side red cell than (59, 136), along the line to the cell.
    // Blue only: final shot spot this many inches closer to the blue wall (x = 144) than red's mirror.
    public static double BLUE_FINAL_SHOT_X_SHIFT = 3;
    public static double[] FINAL_SHOT = {58.97, 135.00, 90};
    // Path 5 curves through here: dips right/down from point 4, then swings up into the shot
    // spot (the team's drawn route). Pedro curve control point (x, y).
    public static double[] PATH_5_BEND = {55, 105};

    // Flower (top wall), from the team's visualizer file. Front (intake) toward the flower.
    public static double[] FLOWER_APPROACH = {46.5874, 109.8841, 90};
    // 9.5 in further into the flower than the visualizer point (y 121.231).
    // Normal-speed drive in stops here (1 in short of the old 130.731)...
    public static double[] FLOWER_INTAKE = {46.5873, 129.731, 90};
    // ...then a slow push the rest of the way into the flower.
    /*
     * Alliance (side-wall) flower, used by the 2x Flower autos INSTEAD of the corner wall
     * intake. The red alliance flower is on the red wall (x = 0) at about y = 46. Same spacing
     * from the wall as the top flower: approach 31.62 in off the wall, normal-speed drive in to
     * 11.77 in, then the same slow push / wait / back-out / lift.
     */
    // y 48: 2 in toward the far side from the original 46.
    public static double[] SIDE_FLOWER_APPROACH = {31.62, 48, 180};
    public static double[] SIDE_FLOWER_INTAKE = {13, 48, 180};
    // Side flower backs out 2 in more than the top flower before lifting the servo.
    public static double SIDE_FLOWER_BACK_UP_IN = 8;

    public static double FLOWER_SLOW_PUSH_IN = 2;        // inches
    public static double FLOWER_SLOW_POWER = 0.3;        // drive power (0-1)
    public static double FLOWER_SLOW_TIMEOUT = 1.5;      // give up if the flower stops it
    public static double FLOWER_INTAKE_WAIT_SECONDS = 1.75; // stay at the flower, intaking
    public static double FLOWER_BACK_UP_IN = 6;        // back up this far BEFORE raising the servo
    public static double FLOWER_SERVO_SECONDS = 0.2;   // time for the servo to move (raising)
    public static double FLOWER_LOWER_SECONDS = 1.0;   // after lowering: wait for the attachment to tip

    // Park spot after the last shot (team's point). Heading 90 = same way the robot already
    // faces after shooting, so it just slides over without turning.
    // Park must not touch the wall: robot is 18 in wide (9 in center-to-side), so x = 13 leaves a 4 in gap.
    public static double[] PARK = {13, 122, 90};

    /*
     * Hive-check autos, far cell NOT tipped: lane between the red and blue hives, driven from the
     * far side to the audience side. The robot turns around on the way to MIDDLE_LANE_TOP (clear
     * of the hives) and then drives the lane without turning: the gap is only about 26 in.
     */
    // Team choice: centered on x = 58 so the robot stays on our half. NOTE: our red hive cells
    // are measured at x ~58 (FieldLM1), so check this line is actually clear on the field.
    public static double[] MIDDLE_LANE_TOP = {60, 116, -90};
    public static double[] MIDDLE_LANE_BOTTOM = {60, 32, -90};

    // Which cell each shot aims at (true = audience-side cell, false = far-side cell).
    public static boolean SHOT_AUDIENCE_CELL = true;
    public static boolean FINAL_SHOT_AUDIENCE_CELL = false;

    // ---------- Timing ----------
    public static double FEED_SECONDS = 3;          // how long to run intake + transfer per volley
    public static double MIN_SPIN_UP_SECONDS = 2.0;
    // Shot 2 (first far-side shot): flywheel has been spinning the whole drive, so 1 s less.
    public static double SHOT_2_MIN_SPIN_UP_SECONDS = 1.0;   // always wait at least this long before feeding
    public static double SHOOT_READY_TIMEOUT = 4.0;   // feed anyway if not aimed/at speed by then
    public static double GARDEN_INTAKE_SECONDS = 0.0; // extra intake time after the last push
    public static double DRIVE_TIMEOUT = 4.0;         // give up on a drive after this long
    public static double AT_END_INCHES = 2.0;         // a drive is done this close to its end

    // ---------- Tag check after the preloads ----------
    // Tags of the cell the preloads go into (game manual 9.9).
    public static int RED_PRELOAD_CELL_FIRST_TAG = 34, RED_PRELOAD_CELL_LAST_TAG = 37; // red audience-side
    public static int BLUE_PRELOAD_CELL_FIRST_TAG = 42, BLUE_PRELOAD_CELL_LAST_TAG = 45; // blue far-side
    // The tag must stay visible this long to take the "shoot that cell again" route...
    public static double TAG_WATCH_SECONDS = 3.0;
    // ...and counts as gone once it hasn't been seen for this long (rides out dropped frames).
    public static double TAG_LOST_GRACE_SECONDS = 0.3;
    public static double TAG_MAX_STALENESS_MS = 200;  // ignore older Limelight frames

    // Time checks in the "shoot again" route (seconds that must be LEFT in the 30 s auto,
    // including time to park afterward). Not enough -> skip straight to parking.
    public static double AUTO_SECONDS = 30;
    public static double RETURN_SHOT_SECONDS_NEEDED = 13;  // drive back to start + shoot + park
    public static double FLOWER_TRIP_SECONDS_NEEDED = 18;  // up the side + top flower + far shot + park
    // Final limit for EVERY auto: with this much time left, stop everything and go park.
    public static double PARK_AT_SECONDS_LEFT = 1.5;
    // false = no forced park, the route runs to the end (for testing). Turn back on for matches.
    public static boolean FORCE_PARK = false;

    // ---------- Hive check at the first far-side shot (hive-check autos) ----------
    // Tags and TAG_CONFIRM_LOOPS come from FarWallTagAutoLM1 (same cell, same test).
    // Once aimed, look this long for the far cell's tags before deciding it isn't tipped up.
    public static double HIVE_CHECK_SECONDS = 0.75;
    // Start that countdown anyway if the robot still isn't aimed after this long.
    public static double HIVE_AIM_TIMEOUT = 1.0;
    // After turning around for the lane: wait until within this of the lane heading (or the timeout).
    public static double LANE_HEADING_TOLERANCE_DEG = 6;
    public static double LANE_TURN_TIMEOUT = 1.0;

    // ---------- Time savers, ALL autos (Pedro autos + FarWall Flower) ----------
    public static boolean TIME_SAVERS = true;              // false = old timings everywhere
    public static double EXTRA_BACK_UP_IN = 1;        // back out 1 in more before lifting
    public static double SHOT_FEED_CUT_SECONDS = 0.5; // shorter feed on every shot but the preloads
    public static double FLOWER_WAIT_CUT_SECONDS = 0.3; // shorter intake wait at each flower
    // Lower the flower servo as the drive to the flower starts (instead of after arriving), and
    // lift it while driving away after the back-out (instead of stopping 0.2 s to lift).
    public static boolean MOVE_SERVO_WHILE_DRIVING = true;

    // ---------- Shooter / intake (same as the teleop) ----------
    public static double INTAKE_POWER = 1;
    public static double TRANSFER_FEED_POWER = 1;
    // When NOT shooting, the transfer turns slowly BACKWARD so balls can't slip through to the
    // flywheel. Negative = backward. Shooting switches it to full forward (TRANSFER_FEED_POWER).
    public static double TRANSFER_HOLD_POWER = 0; // slow reverse hold turned off (was -0.1)
    // After an intake (corner or flower), keep the intake running through the following drives
    // until the next shot starts, so balls that are half in get pulled all the way in.
    public static boolean INTAKE_UNTIL_SHOT = true;
    public static double INTAKE_FIRE_POWER = 1;
    public static double AIM_TOLERANCE_DEG = 3;
    public static double LAUNCHER_TOLERANCE = 50;
    // Fixed shot speed (ticks/s), same launcher PIDF (F = 14.4) and fire feedforward as the teleop.
    public static double SHOT_VELOCITY = 1470;

    private Follower follower;
    private Limelight3A limelight;
    protected String routeNote = "watching preload cell tags";
    private DcMotorEx launcher;
    private LauncherVoltageComp launcherVoltage;
    private RobotGraphs graphs; // FTC Dashboard graphs
    private DcMotor intake;
    private DcMotor transfer;
    private Servo flowerServo;

    protected final List<Step> steps = new ArrayList<>();
    private int stepIndex = 0;
    private boolean stepStarted = false;

    private double flywheelTarget = SHOT_VELOCITY;
    private double intakePower = 0;
    private double transferPower = 0;
    // True from the end of an intake until the next shot (see INTAKE_UNTIL_SHOT).
    private boolean keepIntaking = false;
    // True while a Shoot step is feeding balls.
    private boolean firing = false;
    // Firing boosts, used only when HybridFlywheel.ENABLED is false (old control).
    public static double AUTO_FIRE_FEEDFORWARD = 290;
    private final HybridFlywheel flywheelControl = new HybridFlywheel(AUTO_FIRE_FEEDFORWARD);
    // First shot (preloads from the start) gets a stronger boost.
    public static double FIRST_SHOT_FIRE_FEEDFORWARD = 390;
    private final HybridFlywheel firstShotControl = new HybridFlywheel(FIRST_SHOT_FIRE_FEEDFORWARD);
    private final ElapsedTime autoTimer = new ElapsedTime();
    // True once the 2-seconds-left park has taken over.
    private boolean finalPark = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        // Recalibrate the Pinpoint's gyro while the robot sits still at INIT (prevents heading
        // drift). KEEP THE ROBOT STILL during INIT. The start position is set again at START.
        hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get()).recalibrateIMU();

        // Limelight for the tag check after the preloads (same pipeline as the teleops).
        // Only the Tag and hive-check autos use it; the others don't touch the Limelight at all.
        if (useTagCheck() || useHiveCheck()) {
            limelight = hardwareMap.get(Limelight3A.class, LimelightPositionLM1.LIMELIGHT_NAME);
            if (LimelightPositionLM1.UPLOAD_PIPELINE_AT_INIT) {
                limelight.uploadPipeline(LimelightPositionLM1.PIPELINE_JSON, LimelightPositionLM1.APRILTAG_PIPELINE);
            }
            limelight.pipelineSwitch(LimelightPositionLM1.APRILTAG_PIPELINE);
            limelight.setPollRateHz(100);
            limelight.start();
        }

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Launcher PIDF (40, 0, 0, 14.4) with battery voltage compensation on F.
        launcherVoltage = new LauncherVoltageComp(hardwareMap, launcher);
        graphs = new RobotGraphs(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(BRAKE);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        // Flower servo: same name and up/down positions as the teleop.
        flowerServo = hardwareMap.get(Servo.class, BasicTeleopLM1.FLOWER_SERVO_NAME);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setZeroPowerBehavior(BRAKE);

        buildRoute();
        follower.setPose(startPose());
    }

    @Override
    public void init_loop() {
        Pose s = startPose();
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Place robot at", "x %.0f, y %.0f, heading %.0f deg (back toward the hive)",
                s.x(), s.y(), Math.toDegrees(s.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        // Set again at START in case the Pinpoint was still resetting during INIT.
        follower.setPose(startPose());
        autoTimer.reset();
        // Servo doesn't move until START.
        flowerServo.setPosition(BasicTeleopLM1.FLOWER_UP_POSITION);
    }

    @Override
    public void loop() {
        follower.update();
        intakePower = 0;
        // Slow backward hold only after the first shot (step 0); off before/during it.
        transferPower = stepIndex <= firstShotIndex() ? 0 : TRANSFER_HOLD_POWER;
        firing = false;

        // Final limit: 2 s left and not parking yet -> drop the rest of the route and go park.
        if (FORCE_PARK && !finalPark && timeLeft() <= PARK_AT_SECONDS_LEFT
                && stepIndex < steps.size() && !steps.get(stepIndex).isPark) {
            startFinalPark();
        }

        String stepName = "DONE";
        if (stepIndex < steps.size()) {
            Step step = steps.get(stepIndex);
            stepName = step.name;
            if (!stepStarted) {
                step.begin();
                stepStarted = true;
            }
            if (step.run()) {
                stepIndex++;
                stepStarted = false;
            }
        }

        HybridFlywheel control = stepIndex <= firstShotIndex() ? firstShotControl : flywheelControl;
        launcherVoltage.update();
        double actual = launcher.getVelocity();
        int commanded = control.drive(launcher, launcherVoltage, (int) Math.round(flywheelTarget), actual, firing);
        if (keepIntaking && intakePower == 0) {
            intakePower = INTAKE_POWER;
        }
        intake.setPower(intakePower);
        transfer.setPower(transferPower);

        // Hand the position to RedTeleopLM2 / BlueTeleopLM2.
        Pose p = follower.pose();
        PoseStorage.save(p, alliance());

        telemetry.addData("Step", "%d/%d  %s", Math.min(stepIndex + 1, steps.size()), steps.size(), stepName);
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Route", routeNote);
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Flywheel", "target %.0f, actual %.0f ticks/s", flywheelTarget, actual);
        telemetry.addData("Flywheel control", control.status());
        telemetry.addData("Voltage comp", launcherVoltage.status());
        telemetry.update();

        // FTC Dashboard graphs: http://192.168.43.1:8080/dash
        TelemetryPacket packet = graphs.begin();
        graphs.addFlywheel(packet, flywheelTarget, commanded, actual, firing, control, launcherVoltage);
        graphs.addPose(packet, p);
        packet.put("Power intake", intakePower);
        packet.put("Power transfer", transferPower);
        packet.put("Auto step", stepIndex + 1);
        graphs.send(packet);
    }

    @Override
    public void stop() {
        PoseStorage.save(follower.pose(), alliance());
        follower.stop();
        if (limelight != null) {
            limelight.stop();
        }
        launcher.setVelocity(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    // Replace everything that's left of the route with a straight drive to PARK (no turning).
    private void startFinalPark() {
        finalPark = true;
        routeNote += String.format(" | %.1f s left: parking now", timeLeft());
        while (steps.size() > stepIndex) {
            steps.remove(steps.size() - 1);
        }
        stepStarted = false;
        flywheelTarget = 0;
        keepIntaking = false;
        flowerServo.setPosition(BasicTeleopLM1.FLOWER_UP_POSITION);
        Pose park = pose(PARK);
        steps.add(new Drive("Park (time limit)", new Pose(park.x(), park.y(), follower.pose().heading()),
                null, false, null).park());
    }

    // ---------- Route ----------

    /*
     * false (RedAutoLM1 / BlueAutoLM1): corner wall intake after the first shot.
     * true (Red/BlueLM12xFlowerAuto): the alliance side flower instead of the wall intake.
     */
    protected boolean sideFlowerInsteadOfWall() {
        return false;
    }

    /*
     * Only the preload shot and the tag check are added up front. The tag check then adds the
     * rest of the route: addNormalRoute() (tag gone) or addShootAgainRoute() (tag still there).
     */
    private void buildRoute() {
        if (startAtGarden()) {
            // Spins up on the way, so it's ready to shoot when it gets there.
            steps.add(new Drive("To the garden shot spot", pose(GARDEN_SHOT), null, false, cell(SHOT_AUDIENCE_CELL)));
        }
        steps.add(new Shoot("Shoot preloads from start", cell(SHOT_AUDIENCE_CELL)));
        if (useTagCheck()) {
            steps.add(new CheckPreloadCellTags("Watch preload cell tags"));
        } else {
            routeNote = "normal route (no tag check)";
            addNormalRoute();
        }
    }

    /*
     * false: start at START. true (Red/BlueHiveCheckGarden2xFlowerAutoLM1): start at GARDEN_START,
     * drive to GARDEN_SHOT and shoot the preloads there, then the garden intake.
     */
    protected boolean startAtGarden() {
        return false;
    }

    protected Pose startPose() {
        return pose(startAtGarden() ? GARDEN_START : START);
    }

    // Step number of the preload shot (the garden start drives there first).
    private int firstShotIndex() {
        return startAtGarden() ? 1 : 0;
    }

    /*
     * false (RedAutoLM1, BlueAutoLM1, Red/BlueLM12xFlowerAuto): the original route, no tag check.
     * true (the Tag autos): watch the preload cell's tags after the first shot and pick the route.
     */
    protected boolean useTagCheck() {
        return false;
    }

    /*
     * true (Red/BlueHiveCheck2xFlowerAutoLM1): at the first far-side shot, check with the
     * Limelight that the far cell is tipped up; if not, cross the middle and shoot the preload
     * cell instead.
     */
    protected boolean useHiveCheck() {
        return false;
    }

    /*
     * true (Red/BlueHiveCheckGarden2xFlowerAutoLM1): garden intake first (like RedAutoLM1), then
     * the hive check at the far shot spot, then BOTH flowers: top flower + shot, then the side
     * flower + shot. Use with sideFlowerInsteadOfWall() = false and useHiveCheck() = true.
     */
    protected boolean gardenAndBothFlowers() {
        return false;
    }

    // Tag gone: the original route. Intake, up the side to the final shot, top flower, shoot, park.
    private void addNormalRoute() {
        addFirstIntake();

        Pose finalCell = cell(FINAL_SHOT_AUDIENCE_CELL);
        steps.add(new Drive("Path 3 (back up the side)", pose(POINT_3), null, false, null).passThrough());
        steps.add(new Drive("Path 4 (up the side)", pose(POINT_4), null, false, null));
        steps.add(new Drive("Path 5 (to final shot)", finalShotPose(), point(PATH_5_BEND), false, null));
        if (useHiveCheck()) {
            // Picks addFarShotRoute() (tipped up) or addCrossMiddleRoute() (not tipped).
            steps.add(new CheckFarCellTags("Check far cell is tipped up", finalCell));
        } else {
            addFarShotRoute(SHOT_2_MIN_SPIN_UP_SECONDS);
        }
    }

    // From the final shot spot: shoot the far cell, top flower, shoot again, park.
    protected void addFarShotRoute(double firstShotMinSpinUp) {
        Pose finalCell = cell(FINAL_SHOT_AUDIENCE_CELL);
        // Shoot turns in place so the back points straight at the cell, then fires.
        steps.add(new Shoot("Final shot", finalCell, firstShotMinSpinUp));

        // Top flower intake, then back to the same shot spot.
        addFlowerIntake("top flower", FLOWER_APPROACH, FLOWER_INTAKE, FLOWER_BACK_UP_IN);
        steps.add(new Drive("Back to shot spot", finalShotPose(), null, false, null));
        steps.add(new Shoot("Flower shot", finalCell));

        if (gardenAndBothFlowers()) {
            // Second flower: down the red side to the side flower, then back up to the same
            // far shot spot and shoot the far cell again.
            addSideFlowerFromFarSide();
            steps.add(new Shoot("Side flower shot", finalCell));
        }

        // Park: straight into the park zone, keeping the same heading so there's no turn.
        steps.add(new Drive("Park", pose(PARK), null, false, null).park());
    }

    /*
     * Far cell not tipped up: from the final shot spot, turn around on the way to the top of the
     * lane between the hives, drive the lane without turning, shoot the preload cell from START,
     * then park up the side.
     */
    private void addCrossMiddleRoute() {
        Pose laneTop = pose(MIDDLE_LANE_TOP);
        steps.add(new Drive("To the middle lane (turn around)", laneTop, null, false, null));
        steps.add(new WaitForHeading("Finish turning for the lane", laneTop.heading()));
        steps.add(new Drive("Down the middle lane", pose(MIDDLE_LANE_BOTTOM), null, false, null).passThrough());
        steps.add(new Drive("To the preload shot spot", pose(START), null, false, null));
        steps.add(new Shoot("Shoot preload cell", cell(SHOT_AUDIENCE_CELL), SHOT_2_MIN_SPIN_UP_SECONDS));
        if (gardenAndBothFlowers()) {
            // Far cell wasn't tipped, so the top flower is skipped; the side flower is close to
            // the start, so grab it and shoot the preload cell again from START.
            addFlowerIntake("side flower", SIDE_FLOWER_APPROACH, SIDE_FLOWER_INTAKE, SIDE_FLOWER_BACK_UP_IN);
            steps.add(new Drive("Back to start", pose(START), null, false, null));
            steps.add(new Shoot("Side flower shot (preload cell)", cell(SHOT_AUDIENCE_CELL)));
        }
        addParkFromNearSide();
    }

    /*
     * Tag still visible: intake, back to START and shoot the same cell again, then up the side
     * to the top flower and shoot the far-side cell from the final shot spot, then park.
     * Each big chunk first checks there's enough time left; if not, it parks instead.
     */
    private void addShootAgainRoute() {
        addFirstIntake();
        steps.add(new Decide("Time check: shoot again from start?", () -> {
            if (timeLeft() < RETURN_SHOT_SECONDS_NEEDED) {
                routeNote += String.format(" | %.0f s left: skipped 2nd start shot, parking", timeLeft());
                addParkFromNearSide();
                return;
            }
            steps.add(new Drive("Back to start", pose(START), null, false, null));
            steps.add(new Shoot("Shoot same cell again", cell(SHOT_AUDIENCE_CELL), SHOT_2_MIN_SPIN_UP_SECONDS));
            steps.add(new Decide("Time check: top flower + far shot?", () -> {
                if (timeLeft() < FLOWER_TRIP_SECONDS_NEEDED) {
                    routeNote += String.format(" | %.0f s left: skipped top flower, parking", timeLeft());
                    addParkFromNearSide();
                    return;
                }
                Pose finalCell = cell(FINAL_SHOT_AUDIENCE_CELL);
                steps.add(new Drive("Path 3 (up the side)", pose(POINT_3), null, false, null).passThrough());
                steps.add(new Drive("Path 4 (up the side)", pose(POINT_4), null, false, null));
                addFlowerIntake("top flower", FLOWER_APPROACH, FLOWER_INTAKE, FLOWER_BACK_UP_IN);
                steps.add(new Drive("To final shot spot", finalShotPose(), null, false, null));
                steps.add(new Shoot("Far cell shot", finalCell));
                steps.add(new Drive("Park", pose(PARK), null, false, null).park());
            }));
        }));
    }

    /*
     * From the far shot spot: down the red side (front first, the same lane the route uses to
     * come up), intake the side flower, then back up the side (paths 3-5) to the far shot spot.
     */
    private void addSideFlowerFromFarSide() {
        steps.add(new Drive("Down the side (to point 4)", pose(new double[]{POINT_4[0], POINT_4[1], -90}),
                null, false, null).passThrough());
        steps.add(new Drive("Down the side (to point 3)", pose(new double[]{POINT_3[0], POINT_3[1], -90}),
                null, false, null).passThrough());
        addFlowerIntake("side flower", SIDE_FLOWER_APPROACH, SIDE_FLOWER_INTAKE, SIDE_FLOWER_BACK_UP_IN);
        steps.add(new Drive("Path 3 (back up the side)", pose(POINT_3), null, false, null).passThrough());
        steps.add(new Drive("Path 4 (up the side)", pose(POINT_4), null, false, null));
        steps.add(new Drive("Path 5 (to final shot)", finalShotPose(), point(PATH_5_BEND), false, null));
    }

    // Park from the audience half: up the red side (shooter first, no turning), then into PARK.
    private void addParkFromNearSide() {
        steps.add(new Drive("Park: up the side", pose(POINT_3), null, false, null).passThrough().park());
        steps.add(new Drive("Park: up the side", pose(POINT_4), null, false, null).park());
        steps.add(new Drive("Park", pose(new double[]{PARK[0], PARK[1], POINT_4[2]}), null, false, null).park());
    }

    protected double timeLeft() {
        return AUTO_SECONDS - autoTimer.seconds();
    }

    // The first intake after the preloads: corner wall intake, or the side flower (2x Flower autos).
    protected void addFirstIntake() {
        if (sideFlowerInsteadOfWall()) {
            addFlowerIntake("side flower", SIDE_FLOWER_APPROACH, SIDE_FLOWER_INTAKE, SIDE_FLOWER_BACK_UP_IN);
        } else {
            steps.add(new Drive("Drive to garden", pose(GARDEN_APPROACH), null, false, null).passThrough());
            for (int i = 1; i <= INTAKE_PASSES; i++) {
                if (i > 1) {
                    steps.add(new Drive("Back out " + (i - 1), pose(GARDEN_BACK_OUT), null, true, null, PUSH_TIMEOUT));
                }
                steps.add(new Drive("Push into corner " + i, pose(GARDEN_INTAKE), null, true, null, PUSH_TIMEOUT));
            }
            steps.add(new Wait("Intake corner (wait)", GARDEN_INTAKE_SECONDS, true));
            steps.add(new KeepIntaking());
        }
    }

    /*
     * Flower intake (same for every flower): drive to the approach, lower the flower servo and
     * wait for it to tip, drive in at normal speed, slow push FLOWER_SLOW_PUSH_IN, wait while
     * intaking, back out FLOWER_BACK_UP_IN (straight back along the heading), then lift.
     * approach / intake are red-side {x, y, heading deg}; the intake heading faces the flower.
     */
    protected void addFlowerIntake(String label, double[] approach, double[] intake, double backUpIn) {
        boolean save = TIME_SAVERS;
        if (save) {
            backUpIn += EXTRA_BACK_UP_IN;
        }
        double intakeWait = save ? Math.max(0, FLOWER_INTAKE_WAIT_SECONDS - FLOWER_WAIT_CUT_SECONDS)
                : FLOWER_INTAKE_WAIT_SECONDS;
        boolean servoWhileDriving = save && MOVE_SERVO_WHILE_DRIVING;

        double h = Math.toRadians(intake[2]);
        double back = FLOWER_SLOW_PUSH_IN - backUpIn; // net move along the heading
        double[] backPoint = {intake[0] + back * Math.cos(h), intake[1] + back * Math.sin(h), intake[2]};

        if (servoWhileDriving) {
            // Start lowering now; after the drive, only wait whatever is left of the tip time.
            steps.add(new FlowerServo("Lower flower intake (while driving)", BasicTeleopLM1.FLOWER_DOWN_POSITION, 0));
            steps.add(new Drive("Drive to " + label, pose(approach), null, false, null));
            steps.add(new ServoSettle("Let flower intake finish tipping", FLOWER_LOWER_SECONDS));
        } else {
            steps.add(new Drive("Drive to " + label, pose(approach), null, false, null));
            steps.add(new FlowerServo("Lower flower intake", BasicTeleopLM1.FLOWER_DOWN_POSITION, FLOWER_LOWER_SECONDS));
        }
        steps.add(new Drive("Intake " + label + " (forward)", pose(intake), null, true, null));
        steps.add(new SlowPush("Slow push into " + label, FLOWER_SLOW_PUSH_IN, FLOWER_SLOW_POWER, FLOWER_SLOW_TIMEOUT));
        steps.add(new Wait("Intake " + label + " (wait)", intakeWait, true));
        steps.add(new Drive("Back up " + backUpIn + " in", pose(backPoint), null, true, null));
        // Lift only after the back-out. While driving: don't wait for it, the next drive starts now.
        steps.add(new FlowerServo("Raise flower intake", BasicTeleopLM1.FLOWER_UP_POSITION,
                servoWhileDriving ? 0 : FLOWER_SERVO_SECONDS));
        steps.add(new KeepIntaking());
    }

    // ---------- Steps ----------

    protected abstract static class Step {
        final String name;
        // True for the drives that park; the 2-seconds-left park leaves these alone.
        boolean isPark = false;

        Step(String name) {
            this.name = name;
        }

        void begin() {
        }

        // Returns true when the step is finished.
        abstract boolean run();
    }

    /*
     * Drive along a path to `end` (a straight line, or a curve bending toward `bend`), turning
     * smoothly to end.heading(). Optionally runs the intake, and pre-spins the flywheel for the
     * shot at `spinFor` so it's ready on arrival.
     */
    protected class Drive extends Step {
        final Pose end;
        final Pose bend;
        final boolean runIntake;
        final Pose spinFor;
        final double timeout;
        final ElapsedTime timer = new ElapsedTime();
        // Pass-through: don't brake to a stop at the end; hand straight over to the next path
        // so the robot keeps its speed (only where the next path keeps going the same way).
        boolean passThrough = false;

        Drive passThrough() {
            passThrough = true;
            return this;
        }

        Drive park() {
            isPark = true;
            return this;
        }

        Drive(String name, Pose end, Pose bend, boolean runIntake, Pose spinFor) {
            this(name, end, bend, runIntake, spinFor, DRIVE_TIMEOUT);
        }

        Drive(String name, Pose end, Pose bend, boolean runIntake, Pose spinFor, double timeout) {
            super(name);
            this.end = end;
            this.bend = bend;
            this.runIntake = runIntake;
            this.spinFor = spinFor;
            this.timeout = timeout;
        }

        @Override
        void begin() {
            Pose start = follower.pose();
            // Turn the short way to the end heading.
            double endHeading = start.heading() + wrap(end.heading() - start.heading());
            Path path = (bend == null) ? line(start, end) : curve(start, bend, end);
            path = path.linear(start.heading(), endHeading);
            if (passThrough) {
                path = path.with(Constants.foresightConfig.brakeAtEnd.at(false));
            }
            follower.follow(path);
            if (spinFor != null) {
                flywheelTarget = FlywheelSpeedModel.velocityForDistance(end.distance(spinFor));
            }
            timer.reset();
        }

        @Override
        boolean run() {
            if (runIntake) {
                intakePower = INTAKE_POWER;
            }
            if (passThrough) {
                // Next path starts right away, at full speed.
                return follower.atParametricEnd() || timer.seconds() > timeout;
            }
            boolean arrived = follower.atParametricEnd() && follower.distanceToEndpoint() < AT_END_INCHES;
            if (arrived || timer.seconds() > timeout) {
                follower.hold(end);
                return true;
            }
            return false;
        }
    }

    // Hold position with the back pointed at the cell, wait for the flywheel, then feed.
    protected class Shoot extends Step {
        final Pose cell;
        final ElapsedTime readyTimer = new ElapsedTime();
        final ElapsedTime feedTimer = new ElapsedTime();
        double aimHeading;
        boolean feeding;

        final double minSpinUp;
        // The first shot of every route is the preload shot; only the later shots get cut.
        final boolean preload = steps.stream().noneMatch(s -> s instanceof Shoot);

        Shoot(String name, Pose cell) {
            this(name, cell, MIN_SPIN_UP_SECONDS);
        }

        Shoot(String name, Pose cell, double minSpinUp) {
            super(name);
            this.minSpinUp = minSpinUp;
            this.cell = cell;
        }

        @Override
        void begin() {
            Pose p = follower.pose();
            Pose aimed = aimPose(p, cell);
            aimHeading = aimed.heading();
            follower.hold(aimed);
            flywheelTarget = SHOT_VELOCITY;
            keepIntaking = false;
            feeding = false;
            readyTimer.reset();
        }

        @Override
        boolean run() {
            if (!feeding) {
                boolean aimed = Math.abs(Math.toDegrees(wrap(aimHeading - follower.pose().heading()))) <= AIM_TOLERANCE_DEG;
                boolean atSpeed = Math.abs(launcher.getVelocity() - flywheelTarget) <= LAUNCHER_TOLERANCE;
                boolean spunUp = readyTimer.seconds() > minSpinUp;
                if ((aimed && atSpeed && spunUp) || readyTimer.seconds() > SHOOT_READY_TIMEOUT) {
                    feeding = true;
                    feedTimer.reset();
                }
                return false;
            }
            transferPower = TRANSFER_FEED_POWER;
            intakePower = INTAKE_FIRE_POWER;
            firing = true;
            double feed = (TIME_SAVERS && !preload)
                    ? Math.max(0, FEED_SECONDS - SHOT_FEED_CUT_SECONDS) : FEED_SECONDS;
            return feedTimer.seconds() > feed;
        }
    }

    /*
     * Slow straight push forward (intake first) at a fixed low power, intake on, until the robot
     * has moved `inches` or `timeout` runs out. Then it holds where it stopped.
     */
    private class SlowPush extends Step {
        final double inches, power, timeout;
        final ElapsedTime timer = new ElapsedTime();
        Pose startPose;

        SlowPush(String name, double inches, double power, double timeout) {
            super(name);
            this.inches = inches;
            this.power = power;
            this.timeout = timeout;
        }

        @Override
        void begin() {
            startPose = follower.pose();
            follower.manual(power, 0, 0);
            timer.reset();
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            follower.manual(power, 0, 0);
            if (follower.pose().distance(startPose) >= inches || timer.seconds() > timeout) {
                follower.hold(follower.pose());
                return true;
            }
            return false;
        }
    }

    // Move the flower servo and give it time to get there (intake keeps running).
    // Turns on keepIntaking (instant step).
    private class KeepIntaking extends Step {
        KeepIntaking() {
            super("Keep intaking until the next shot");
        }

        @Override
        void begin() {
            keepIntaking = INTAKE_UNTIL_SHOT;
        }

        @Override
        boolean run() {
            return true;
        }
    }

    // Time since the flower servo was last told to move.
    private final ElapsedTime servoMoveTimer = new ElapsedTime();

    // Wait (intake on) until the flower servo has had `seconds` since it was told to move.
    private class ServoSettle extends Step {
        final double seconds;

        ServoSettle(String name, double seconds) {
            super(name);
            this.seconds = seconds;
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            return servoMoveTimer.seconds() >= seconds;
        }
    }

    private class FlowerServo extends Step {
        final double position;
        final double seconds;
        final ElapsedTime timer = new ElapsedTime();

        FlowerServo(String name, double position, double seconds) {
            super(name);
            this.position = position;
            this.seconds = seconds;
        }

        @Override
        void begin() {
            flowerServo.setPosition(position);
            servoMoveTimer.reset();
            timer.reset();
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            return timer.seconds() > seconds;
        }
    }

    /*
     * After the preloads: stay aimed and watch the preload cell's tags. Leaves as soon as the
     * tag is gone (normal route), or after it has stayed visible for TAG_WATCH_SECONDS
     * (shoot-again route). Adds the chosen route to the step list.
     */
    private class CheckPreloadCellTags extends Step {
        final ElapsedTime watchTimer = new ElapsedTime();
        final ElapsedTime sinceSeen = new ElapsedTime();

        CheckPreloadCellTags(String name) {
            super(name);
        }

        @Override
        void begin() {
            watchTimer.reset();
            sinceSeen.reset();
        }

        @Override
        boolean run() {
            if (preloadCellTagVisible()) {
                sinceSeen.reset();
            }
            if (sinceSeen.seconds() > TAG_LOST_GRACE_SECONDS) {
                routeNote = String.format("tag gone at %.1f s: normal route", autoTimer.seconds());
                addNormalRoute();
                return true;
            }
            if (watchTimer.seconds() >= TAG_WATCH_SECONDS) {
                routeNote = String.format("tag still seen at %.1f s: shoot-again route", autoTimer.seconds());
                addShootAgainRoute();
                return true;
            }
            return false;
        }
    }

    /*
     * Hive check on arriving at the final shot spot: hold aimed at the far cell (flywheel already
     * spinning) and look for that cell's tags. Seen TAG_CONFIRM_LOOPS loops in a row -> tipped
     * up: shoot right away (addFarShotRoute). None within HIVE_CHECK_SECONDS of being aimed ->
     * not tipped: addCrossMiddleRoute.
     */
    private class CheckFarCellTags extends Step {
        final Pose cell;
        final ElapsedTime stepTimer = new ElapsedTime();
        final ElapsedTime lookTimer = new ElapsedTime();
        double aimHeading;
        boolean looking;
        int tagStreak;

        CheckFarCellTags(String name, Pose cell) {
            super(name);
            this.cell = cell;
        }

        @Override
        void begin() {
            Pose aimed = aimPose(follower.pose(), cell);
            aimHeading = aimed.heading();
            follower.hold(aimed);
            flywheelTarget = SHOT_VELOCITY;
            looking = false;
            tagStreak = 0;
            stepTimer.reset();
        }

        @Override
        boolean run() {
            tagStreak = farCellTagVisible() ? tagStreak + 1 : 0;
            if (tagStreak >= FarWallTagAutoLM1.TAG_CONFIRM_LOOPS) {
                routeNote = String.format("far cell tags seen at %.1f s: tipped up, shooting", autoTimer.seconds());
                // The check already used part of the usual settle time before the shot.
                addFarShotRoute(Math.max(0, SHOT_2_MIN_SPIN_UP_SECONDS - stepTimer.seconds()));
                return true;
            }
            if (!looking) {
                boolean aimed = Math.abs(Math.toDegrees(wrap(aimHeading - follower.pose().heading()))) <= AIM_TOLERANCE_DEG;
                if (aimed || stepTimer.seconds() > HIVE_AIM_TIMEOUT) {
                    looking = true;
                    lookTimer.reset();
                }
            } else if (lookTimer.seconds() > HIVE_CHECK_SECONDS) {
                routeNote = String.format("no far cell tags at %.1f s: not tipped, crossing the middle", autoTimer.seconds());
                addCrossMiddleRoute();
                return true;
            }
            return false;
        }
    }

    // Hold position until the robot has turned to `heading` (or the timeout runs out).
    private class WaitForHeading extends Step {
        final double heading;
        final ElapsedTime timer = new ElapsedTime();

        WaitForHeading(String name, double heading) {
            super(name);
            this.heading = heading;
        }

        @Override
        void begin() {
            timer.reset();
        }

        @Override
        boolean run() {
            boolean turned = Math.abs(Math.toDegrees(wrap(heading - follower.pose().heading()))) <= LANE_HEADING_TOLERANCE_DEG;
            return turned || timer.seconds() > LANE_TURN_TIMEOUT;
        }
    }

    // True if the Limelight currently sees a tag of the cell the preloads were shot into.
    private boolean preloadCellTagVisible() {
        boolean red = alliance() == FieldLM1.Alliance.RED;
        return tagVisible(red ? RED_PRELOAD_CELL_FIRST_TAG : BLUE_PRELOAD_CELL_FIRST_TAG,
                red ? RED_PRELOAD_CELL_LAST_TAG : BLUE_PRELOAD_CELL_LAST_TAG);
    }

    // True if the Limelight currently sees a tag of the cell the final shot goes into
    // (red far-side cell / blue audience-side cell: the FarWallTagAutoLM1 cell).
    private boolean farCellTagVisible() {
        boolean red = alliance() == FieldLM1.Alliance.RED;
        return tagVisible(red ? FarWallTagAutoLM1.RED_CELL_FIRST_TAG : FarWallTagAutoLM1.BLUE_CELL_FIRST_TAG,
                red ? FarWallTagAutoLM1.RED_CELL_LAST_TAG : FarWallTagAutoLM1.BLUE_CELL_LAST_TAG);
    }

    // True if the Limelight's latest fresh frame has a tag with an ID from first to last.
    private boolean tagVisible(int first, int last) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > TAG_MAX_STALENESS_MS) {
            return false;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= first && id <= last) {
                return true;
            }
        }
        return false;
    }

    // Runs once and finishes right away: used to pick the next part of the route at runtime.
    protected class Decide extends Step {
        final Runnable action;

        Decide(String name, Runnable action) {
            super(name);
            this.action = action;
        }

        @Override
        boolean run() {
            action.run();
            return true;
        }
    }

    // Stay put for a while, optionally running the intake.
    protected class Wait extends Step {
        final double seconds;
        final boolean runIntake;
        final ElapsedTime timer = new ElapsedTime();

        Wait(String name, double seconds, boolean runIntake) {
            super(name);
            this.seconds = seconds;
            this.runIntake = runIntake;
        }

        @Override
        void begin() {
            timer.reset();
        }

        @Override
        boolean run() {
            if (runIntake) {
                intakePower = INTAKE_POWER;
            }
            return timer.seconds() > seconds;
        }
    }

    // ---------- Field helpers ----------

    // A route pose (red side) on this alliance's side of the field.
    // Final shot spot for this alliance. Blue only: shifted BLUE_FINAL_SHOT_X_SHIFT toward the
    // blue wall (+x) after mirroring.
    protected Pose finalShotPose() {
        Pose p = pose(FINAL_SHOT);
        if (alliance() == FieldLM1.Alliance.BLUE) {
            p = new Pose(p.x() + BLUE_FINAL_SHOT_X_SHIFT, p.y(), p.heading());
        }
        return p;
    }

    protected Pose pose(double[] xyHeadingDeg) {
        return toAlliance(new Pose(xyHeadingDeg[0], xyHeadingDeg[1], Math.toRadians(xyHeadingDeg[2])));
    }

    // A route point (red side, no heading) on this alliance's side of the field.
    protected Pose point(double[] xy) {
        return toAlliance(new Pose(xy[0], xy[1], 0));
    }

    /*
     * The real (measured) cell that matches red's audience-side or far-side cell on this
     * alliance's side. The route is rotated 180 deg for blue, so red's audience-side cell
     * becomes blue's FAR-side cell and vice versa.
     */
    protected Pose cell(boolean redAudienceSide) {
        if (alliance() == FieldLM1.Alliance.RED) {
            return redAudienceSide ? FieldLM1.audienceCell(FieldLM1.Alliance.RED) : FieldLM1.farCell(FieldLM1.Alliance.RED);
        }
        return redAudienceSide ? FieldLM1.farCell(FieldLM1.Alliance.BLUE) : FieldLM1.audienceCell(FieldLM1.Alliance.BLUE);
    }

    // Blue = red rotated 180 degrees around the field center.
    private Pose toAlliance(Pose red) {
        if (alliance() == FieldLM1.Alliance.RED) {
            return red;
        }
        double size = FieldLM1.FIELD_SIZE;
        return new Pose(size - red.x(), size - red.y(), wrap(red.heading() + Math.PI));
    }

    // Same spot, heading turned so the BACK (shooter) points at the cell.
    private static Pose aimPose(Pose spot, Pose cell) {
        double faceCell = Math.atan2(cell.y() - spot.y(), cell.x() - spot.x());
        return new Pose(spot.x(), spot.y(), wrap(faceCell + Math.PI));
    }

    // Keep an angle between -180 and 180 degrees (in radians).
    private static double wrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
