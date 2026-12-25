package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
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
import org.firstinspires.ftc.teamcode.Java.Teleop.TeleopLM3;
import org.firstinspires.ftc.teamcode.Java.Teleop.OdometryAimTeleop;
import org.firstinspires.ftc.teamcode.Java.Teleop.LockOnAim;
import org.firstinspires.ftc.teamcode.Java.Teleop.HiveTracker;
import org.firstinspires.ftc.teamcode.Java.Teleop.HiveCamera;
import org.firstinspires.ftc.teamcode.Java.Teleop.AimController;
import org.firstinspires.ftc.teamcode.Java.Shooter.VolleyFeeder;
import org.firstinspires.ftc.teamcode.Java.Shooter.FlywheelController;
import org.firstinspires.ftc.teamcode.Java.Teleop.BasicTeleopLM1;
import org.firstinspires.ftc.teamcode.Java.Teleop.LimelightPositionLM1;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Java.Shooter.LauncherVoltageComp;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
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
 * FINAL PARK (every auto): when PARK_AT_SECONDS_LEFT (0.25 s) are left and the robot isn't already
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
     * Garden start (2Tip autos, START_BY_GARDEN): front (intake) against the audience wall, robot's
     * garden side lined up with the tile seam at x = 24 (robot is 15 in wide, so its center is at
     * 31.5). y 12 = touching the wall, same as START. It moves GARDEN_SHOT_OFF_WALL_IN off the
     * wall, turns to the hive and shoots the preloads there. Turning ~24 deg needs about 2.4 in or
     * the front corner hits the wall. false = the old START (58, 12).
     */
    public static boolean START_BY_GARDEN = false;
    public static double[] GARDEN_START = {31.5, 12, -90};
    public static double GARDEN_SHOT_OFF_WALL_IN = 3, GARDEN_TURN_AFTER_IN = 2;
    // From there: finish turning to the garden here, then onto the sweep line.
    public static double[] GARDEN_START_TURN = {34, 17, 180}, GARDEN_START_APPROACH = {29, 9.5, 180};
    /*
     * Garden intake: the 4 balls sit in a row along the audience wall in the corner. The robot
     * lines up beside the row, facing the red wall (heading 180), and sweeps along the audience
     * wall into the balls as a line, intake first. y = 8.5 keeps the robot's side about 1 in off
     * the audience wall (robot is 15 in wide). Full speed up to GARDEN_SLOW_START (front just
     * short of the first ball), then half speed through the balls. Sweeps aim at x = 0, well past
     * the red wall, so the robot keeps pushing all the way in until the wall stops it (Pedro
     * doesn't ease off early); each sweep then ends on its timeout. Was: from above, down along the red wall ({8, 24} ->
     * {8, 8}, heading -90).
     */
    // Line up beside the row of balls, facing the red wall (front first).
    // Turn to face the garden here first (robot corners swing out ~10.6 in while turning, so turning
    // down at y 8.5 hit the wall), then slide down to the sweep line without turning.
    public static double[] GARDEN_TURN = {46, 20, 180};  // was y 16
    public static double[] GARDEN_APPROACH = {32, 9.5, 180}; // sweep line y 9.5 (was 8.5): 2 in off the wall
    // Sweep along the audience wall into the balls, front (intake) first.
    // GARDEN_APPROACH_SPEED to here: the intake (7.5 in ahead of center) is about halfway along the row of
    // balls (was x 31, just short of them)...
    public static double[] GARDEN_SLOW_START = {13, 9.5, 180}; // was x 16
    // ...then slow into the balls, aiming past the wall.
    public static double[] GARDEN_INTAKE = {-2, 9.5, 180}; // was x 0
    // Back out to here between sweeps, then sweep in again.
    public static double[] GARDEN_BACK_OUT = {24, 9.5, 180};
    public static int INTAKE_PASSES = 1;          // total sweeps into the balls (was 2)
    // Sweeps into the balls drive at this fraction of full speed (the back-out stays full speed).
    public static double GARDEN_SWEEP_SPEED = 0.39; // same motor power as 0.6 before the 2026-12-23 Pedro tune
    // After the sweep stops: push this much farther in, harder (ends early at the wall). 0 = off.
    public static double GARDEN_EXTRA_PUSH_IN = 4;
    public static double GARDEN_EXTRA_PUSH_POWER = 0.6;
    public static double GARDEN_EXTRA_PUSH_TIMEOUT = 0.8;
    // Speed along the wall up to GARDEN_SLOW_START (was full speed).
    public static double GARDEN_APPROACH_SPEED = 0.45; // same motor power as 0.7 before the 2026-12-23 Pedro tune
    // Long enough that each sweep reaches the wall before it gives up (was 2.0 / 1.5 s).
    public static double FIRST_PUSH_TIMEOUT = 2.75; // first sweep: ~24 in at 60% speed
    public static double SWEEP_TIMEOUT = 2.0;     // later sweeps: ~17 in at 60% speed
    public static double PUSH_TIMEOUT = 0.85;     // seconds per back-out

    // Path 3: back out of the garden up the red side, shooter (back) first.
    public static double[] POINT_3 = {26.1485, 63.593, -102.4396};
    // Path 4: keep going up the red side, shooter first.
    public static double[] POINT_4 = {27.3506, 117.0332, -91.2886};
    // Path 5: to the final shot spot = the START mirrored to the far side (y -> 144 - y, heading
    // flipped): front toward the far wall, shooter toward the hive.
    // 1 in closer to the far-side red cell than (59, 136), along the line to the cell.
    // Blue only: final shot spot this many inches closer to the blue wall (x = 144) than red's mirror.
    public static double BLUE_FINAL_SHOT_X_SHIFT = 0; // was 3: blue is now an exact 180 deg copy of red
    // 3 in closer to the far cell than (62.97, 135), along the line to it. x stays ~4 in farther
    // from the top flower than the original 58.97 (it was hitting the flower).
    // Then another 2 in closer (was {62.73, 132.0}).
    public static double[] FINAL_SHOT = {62.57, 130.0, 90};
    // Path 5 curves through here, then up into the shot spot. Was (55, 105); moved right so the
    // robot comes up from the hive side, away from the top flower (x ~47), while it turns.
    // Pedro curve control point (x, y).
    public static double[] PATH_5_BEND = {68, 108};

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

    // Flower servo down position at the TOP flower (a bit higher than the usual down position).
    public static double TOP_FLOWER_DOWN_POSITION = 0.02;

    public static double FLOWER_SLOW_PUSH_IN = 2;        // inches
    // Red/Blue2TipAuto flowers: push this much farther in than FLOWER_SLOW_PUSH_IN.
    public static double FLOWER_GRAB_EXTRA_IN = 1;
    // Side flower (against the red wall): was still going in too far, so 1 in LESS than the
    // usual push (push = 1 in).
    public static double SIDE_FLOWER_GRAB_EXTRA_IN = -1;
    public static double FLOWER_SLOW_POWER = 0.4;        // drive power (0-1), was 0.3
    // One jiggle at each flower after the intake wait: back out this far, push back in (0 = off).
    public static double FLOWER_JIGGLE_IN = 2; // (old in/out jiggle, no longer used)
    // Jiggle at each flower: turn this many degrees left, then right, then back (0 = off).
    public static double FLOWER_JIGGLE_DEG = 6;
    // Garden + 2 flowers: back out this far from the top flower shot spot before lowering the
    // flower intake and going in.
    // (Was 4: the shot spot itself is 2.1 in farther back now, so this ends at the same place.)
    public static double FLOWER_PRE_BACK_OUT_IN = 1.9;
    // Garden + 2 flowers autos: jiggle this long, plus the flower wait times.
    public static double FLOWER_JIGGLE_SECONDS = 0.35;
    // Meanwhile the flower intake servo goes back and forth between these two (higher = up), this
    // long at each.
    public static double[] FLOWER_SERVO_JIGGLE = {0.018, 0.022};
    public static double FLOWER_SERVO_JIGGLE_SECONDS = 0.15;
    public static double FLOWER_JIGGLE_TIMEOUT = 0.3;    // each turn of the jiggle (left, right, back)
    // Each flower intake is 2 s shorter: slow push 1.5 -> 1.0, wait 1.75 -> 0.75, lower 1.0 -> 0.5.
    public static double FLOWER_SLOW_TIMEOUT = 1.0;      // give up if the flower stops it
    public static double FLOWER_INTAKE_WAIT_SECONDS = 0.2; // was 0.4 (0.75 before that)
    public static double FLOWER_BACK_UP_IN = 6;        // back up this far BEFORE raising the servo
    public static double FLOWER_SERVO_SECONDS = 0.2;   // time for the servo to move (raising)
    public static double FLOWER_LOWER_SECONDS = 0.5;   // after lowering: wait for the attachment to tip
    // Garden + 2 flowers autos: back out this far from the top flower, then shoot from there.
    // 2.1 more than the old 6 = 2 in closer to the far cell.
    public static double FLOWER_SHOT_BACK_UP_IN = 8.1;

    /*
     * 2Tip autos: the flower intake sticks out ~6 in past the front when it's down, so it's only
     * down for the flowers, and it moves while driving so no time is lost. Inches driven:
     */
    // Lift: after backing out this far from the flower (more than its 6 in, so the tip is out).
    public static double FLOWER_LIFT_AFTER_IN = 7.5;
    // The side flower backs out this much more, so the lift happens before it turns away.
    public static double SIDE_FLOWER_EXTRA_BACK_UP_IN = 1;
    // Lower for the side flower: this far (straight line) from the top flower shot spot...
    public static double SIDE_LOWER_AFTER_IN = 55;
    // ...or this far from the preload spot (3 tip autos)...
    public static double SIDE_LOWER_FROM_PRELOAD_SPOT_IN = 18;
    // ...or this far from START (far cell not tipped): not sooner, the robot is still turning
    // past the audience wall.
    public static double SIDE_LOWER_FROM_START_IN = 36;

    /*
     * 2Tip autos: each long leg is ONE curve, no stops or corners. Red side; the x, y points are
     * Pedro curve control points. Sizes from the game manual (TU14, section 9): loading (park) zone
     * x 0-11, y 96-120; hive frame x 47-97, y 52-92; flowers stick out about 4.7 in.
     * These stay about 6 in off the frame and 10+ in off the park zone.
     */
    public static double[] GARDEN_TO_SHOT_BEND = {29, 100};
    public static double[] SHOT_TO_SIDE_BEND = {30, 105};
    public static double[] SIDE_TO_SHOT_BEND = {30, 100};
    // Side flower line-up spot for the 2Tip autos (closer than SIDE_FLOWER_APPROACH: less driving).
    public static double[] SIDE_FLOWER_NEAR = {24, 48, 180};
    // Far cell not tipped: from START to the park spot, around the corner of the hive frame.
    public static double[] START_TO_PARK_LEFT_BEND = {22, 40};
    public static double[] START_TO_PARK_RIGHT_BEND = {28, 40};
    public static double LONG_DRIVE_TIMEOUT = 6; // the long curves take more than DRIVE_TIMEOUT

    // Park spot after the last shot (team's point). Heading 90 = same way the robot already
    // faces after shooting, so it just slides over without turning.
    // Park must not touch the wall: robot is 15 in wide (7.5 in center-to-side), so x = 13 leaves a 5.5 in gap.
    public static double[] PARK = {13, 122, 90};
    // Right half of the park zone, seen by our drivers (audience end): PARK mirrored about the
    // zone's middle (y 108). PARK is the left half. Both overlap the zone by about 5 x 5 in.
    public static double[] PARK_RIGHT = {13, 94, 90};
    // Park from the far shot spot goes through here first, so it stays clear of the top flower.
    public static double[] PARK_VIA = {55, 116, 90};

    /*
     * Hive-check autos, far cell NOT tipped: lane between the red and blue hives, driven from the
     * far side to the audience side. The robot turns around on the way to MIDDLE_LANE_TOP (clear
     * of the hives) and then drives the lane without turning: the gap is only about 26 in.
     */
    // x 72 = the middle of the field, halfway between the two hives (was 60, through our hive).
    public static double[] MIDDLE_LANE_TOP = {72, 116, -90};
    public static double[] MIDDLE_LANE_BOTTOM = {72, 32, -90};

    // Which cell each shot aims at (true = audience-side cell, false = far-side cell).
    public static boolean SHOT_AUDIENCE_CELL = true;
    public static boolean FINAL_SHOT_AUDIENCE_CELL = false;

    // ---------- Timing ----------
    public static double FEED_SECONDS = 3;          // how long to run intake + transfer per volley
    public static double PRELOAD_FEED_SECONDS = 1.5; // preload volley (was the full FEED_SECONDS, 3)
    // A push into the garden wall or a flower ends early once the robot stops moving: it moved
    // less than STALL_INCHES in the last STALL_WINDOW_SECONDS (checked after STALL_MIN_SECONDS).
    public static double STALL_INCHES = 0.3;
    public static double STALL_WINDOW_SECONDS = 0.2;
    public static double STALL_MIN_SECONDS = 0.4;
    public static double MIN_SPIN_UP_SECONDS = 2.0;
    // Preload shot: 1 s less than MIN_SPIN_UP_SECONDS (the flywheel starts at START).
    public static double PRELOAD_MIN_SPIN_UP_SECONDS = 1.3; // was 1.0
    public static double PRELOAD_READY_TIMEOUT = 1.8;       // preloads: feed anyway after this long (was 1.5)
    // Added to SHOT_VELOCITY for the preloads only (1445 - 30 = 1415).
    public static double PRELOAD_SPEED_TRIM = -30;
    // Garden + 2 flowers autos, every shot after the preloads: the flywheel never stops between
    // shots, so it is already up to speed from the drive. Still waits until aimed and at speed.
    public static double LATER_SHOT_MIN_SPIN_UP_SECONDS = 0.3;
    // Garden + 2 flowers autos: feed time for each far-side shot.
    public static double FAR_FEED_SECONDS = 1.0; // was 1.5
    // Every shot from the far shot spot aims this many degrees to the shooter's left (toward the
    // blue hive on red; mirrored on blue). Counterclockwise, so the same on both alliances.
    public static double FAR_SHOT_AIM_OFFSET_DEG = 10; // was 5
    // The preload shot aims this many degrees to the shooter's left too (the shooter is tilted;
    // counterclockwise, same on both alliances).
    public static double PRELOAD_AIM_OFFSET_DEG = 10; // was 5
    // Shot 2 (first far-side shot): flywheel has been spinning the whole drive, so 1 s less.
    public static double SHOT_2_MIN_SPIN_UP_SECONDS = 1.0;   // always wait at least this long before feeding
    public static double SHOOT_READY_TIMEOUT = 1.5;   // feed anyway after this long, no matter what (was 4)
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
    public static double PARK_AT_SECONDS_LEFT = 0.25; // was 1.0
    // false = no forced park, the route runs to the end (for testing). Turn back on for matches.
    public static boolean FORCE_PARK = true;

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
    // false: the flower intake only lowers once the robot has stopped at the flower.
    public static boolean MOVE_SERVO_WHILE_DRIVING = false;

    // ---------- Shooter / intake (same as the teleop) ----------
    public static double INTAKE_POWER = 1;
    public static double TRANSFER_FEED_POWER = 1;
    // When NOT shooting, the transfer turns slowly BACKWARD so balls can't slip through to the
    // flywheel. Negative = backward. Shooting switches it to full forward (TRANSFER_FEED_POWER).
    public static double PRELOAD_TRANSFER_POWER = -0.15; // from START until the preloads start feeding
    public static double TRANSFER_HOLD_POWER = 0; // slow reverse hold turned off (was -0.1)
    // Whenever the intake runs (and it isn't shooting): transfer in reverse at 50%.
    public static double TRANSFER_INTAKE_POWER = -0.5;
    // After an intake (corner or flower), keep the intake running through the following drives
    // until the next shot starts, so balls that are half in get pulled all the way in.
    public static boolean INTAKE_UNTIL_SHOT = true;
    // true: the intake runs the whole auto (every drive, wait and shot), not just at intakes.
    public static boolean INTAKE_WHOLE_AUTO = true;
    public static double INTAKE_FIRE_POWER = 1;
    public static double AIM_TOLERANCE_DEG = 3;
    public static double LAUNCHER_TOLERANCE = 50;
    // Feeding starts only once the flywheel is no more than this far BELOW target (it may still
    // be up to LAUNCHER_TOLERANCE above). Was 50 below: ball 1 of a volley came out a touch slow.
    public static double FEED_START_BELOW_TPS = 10;
    // Pause the transfer this long, this far into the feed (fraction of the feed time), so the
    // flywheel catches up before the last ball (ball 4 was short). 0 = no pause. The feed gets
    // this much longer.
    public static double FEED_PAUSE_SECONDS = 0.15;
    // Preload volley: wait for the flywheel to recover between balls (teleop logic, numbers from
    // BasicTeleopLM1 RECOVER_*) instead of the timed pause.
    public static boolean PRELOAD_WAIT_FOR_SPEED = true;
    // After every shot, keep feeding (transfer + intake forward, flywheel on) this long while the
    // robot drives off, so a ball that didn't go still gets shot. 0 = off.
    public static double POST_SHOT_FEED_SECONDS = 1.0;
    public static double FEED_PAUSE_AT_FRACTION = 0.7;
    // Shots from the top flower shot spot (garden + 2 flowers): a tad slower than SHOT_VELOCITY.
    public static double FLOWER_SPOT_SPEED_TRIM = -25;
    // Fixed shot speed (ticks/s), same launcher PIDF (F = 14.4) and fire feedforward as the teleop.
    public static double SHOT_VELOCITY = 1445; // was 1470: blanket -25 on every auto shot

    // 2Tip autos: true = after the top flower shot, also go to the side flower and shoot once more.
    // false = preloads, garden + shot, top flower + shot, park.
    public static boolean SIDE_FLOWER_TRIP = false;

    /*
     * ---------- 3 tip autos (Red/Blue3TipAutoLM3) ----------
     * The 2Tip route, then: the partner's 4 preloads, shoot them at the preload cell from the
     * preload spot, side flower, shoot again from the same spot, then push the partner into the
     * park zone with our back (parks both robots; partly in the zone counts).
     * The partner starts against our side wall with its back edge on the tile seam at y = 72 and
     * its 4 preloads in a row along its field side, touching it (about x 17, y 73.5 to 83.6).
     */
    public static double[] PARTNER_LINE_UP = {31, 78.5, 180};
    public static double[] PARTNER_LINE_UP_BEND = {33, 100}; // from the far shot spot
    public static double PARTNER_TURN_DONE = 0.7; // facing the partner by this fraction of that drive
    // Aims through the partner, so it keeps driving and intaking until the partner stops it.
    public static double[] PARTNER_INTAKE = {8, 78.5, 180};
    public static double PARTNER_INTAKE_SPEED = 0.5;   // fraction of full speed
    public static double PARTNER_INTAKE_TIMEOUT = 2.5; // give up if the odometry never says "stopped"
    public static double PARTNER_INTAKE_WAIT_SECONDS = 0.3; // intake a bit longer once stopped
    public static double PARTNER_BACK_OFF_IN = 4;      // straight back before turning (corner swing)
    public static double[] PARTNER_TO_SPOT_BEND = {26, 60}; // from the partner, bowed away from the hive
    // FAST_FLOWER_EXTRA_WAIT_SECONDS for the side flower of these autos (short on time).
    public static double THREE_TIP_SIDE_EXTRA_WAIT_SECONDS = 0.1;
    // Garden to the far shot, bowed out around the partner and its balls.
    // (two bends: the lane between the partner's balls and the hive frame is only about 28 in wide).
    public static double[] PARTNER_GARDEN_BEND = {40, 30}, PARTNER_GARDEN_BEND_2 = {24, 85};
    // The same from the side flower (garden last autos).
    public static double[] PARTNER_SIDE_BEND = {42, 55}, PARTNER_SIDE_BEND_2 = {26, 100};
    // Behind the partner (between it and the side flower), back toward it. Then push to this y.
    public static double[] PUSH_LINE_UP = {9, 61, -90};
    public static double[] PUSH_BEND = {26, 58};
    public static double PUSH_TO_Y = 92, PUSH_POWER = 0.8, PARTNER_PUSH_TIMEOUT = 4;
    public static double PUSH_HEADING_KP = 1.5; // keeps the back square while pushing (power per radian)
    // Skip ahead to the push when less than this is left: before the side flower, before shooting it,
    // and before the partner's balls.
    // The two side flower checks are off for now (0 = never skip); they were 8.5 and 5.4.
    public static double SIDE_FLOWER_SECONDS_NEEDED = 0, SIDE_SHOT_SECONDS_NEEDED = 0,
            PARTNER_BALLS_SECONDS_NEEDED = 9.8;
    // 3rd tip check, at the preload spot with the partner's balls: preload cell tags not seen within
    // HIVE_CHECK_SECONDS = the far cell (2nd tip) never finished. Then go back around and shoot them
    // into the far cell instead, and push the partner in (or just park, if there's no time for that).
    public static double[] BACK_AROUND_BEND = {34, 50}, BACK_AROUND_BEND_2 = {24, 90}; // to the far shot spot
    public static double[] FAR_TO_PUSH_BEND = {28, 70}, FAR_TO_PUSH_BEND_2 = {28, 45}; // from there, around the partner
    public static double[] PARK_ABOVE_PARTNER = {13, 112, 90};
    public static double BACK_AROUND_SECONDS_NEEDED = 5.5, PUSH_FROM_FAR_SECONDS_NEEDED = 4.5;

    // ---------- Fast mode (2Tip, HiveCheck2xFlower and LM12xFlower autos) ----------
    // true: every shot after the preloads works like the LM3 teleop (tag aim, speed from the tag
    // distance, FlywheelController, VolleyFeeder), and the waits below are shorter. false = the old way.
    // The preload shot never changes.
    public static boolean FAST_MODE = true;
    // Added to the teleop's speed for these shots only (ticks/s). Raise it if they land short.
    public static double FAST_SPEED_TRIM = 0;
    public static double FAR_SPEED_TRIM = 15; // extra ticks/s on the far cell shots only (fast mode)
    // The tags must point within this of where the odometry says the cell is, or they're ignored.
    public static double TAG_AGREE_DEG = 20, TAG_AGREE_IN = 12;
    // Tags are still used for this long after they were last seen (seconds).
    public static double TAG_REMEMBER_SECONDS = 4;
    // Turning by tags starts once the robot is this close to the shot spot and this slow.
    public static double SPOT_INCHES = 4, SPOT_SPEED = 8, SPOT_TIMEOUT = 0.8;
    // Same, right after backing out of the top flower: it backs out past the shot spot (so the
    // flower intake lifts clear of the flower), then comes back to it.
    public static double FLOWER_SPOT_INCHES = 1.5;
    // Longest from arriving to the first ball (seconds).
    public static double FAST_READY_TIMEOUT = 1.5;
    // A volley ends once this many balls hit the wheel, or none did for FAST_QUIET_SECONDS. Always
    // between the MIN and the MAX.
    public static int VOLLEY_BALLS = 4;
    public static double FAST_MIN_FEED = 0.75, FAST_QUIET_SECONDS = 0.3, FAST_MAX_FEED = 1.15;
    // The preload volley also ends once 4 balls were seen leaving (this long after the last one).
    public static double PRELOAD_LAST_BALL_SECONDS = 0.15, PRELOAD_DROP_TPS = 45;
    // Keep feeding this long while driving off (POST_SHOT_FEED_SECONDS in the other autos).
    public static double FAST_POST_SHOT_FEED = 0.5;
    // Garden speeds (GARDEN_APPROACH_SPEED and GARDEN_SWEEP_SPEED in the other autos).
    public static double FAST_GARDEN_APPROACH_SPEED = 0.58, FAST_GARDEN_SWEEP_SPEED = 0.45; // 0.9, 0.7 before the 2026-12-23 tune
    // The push after the sweep may stop this soon if the robot is already against the wall.
    public static double FAST_PUSH_STALL_MIN = 0.2;
    // Backing out of a flower: start the next move after this many inches instead of stopping first.
    public static double FAST_BACK_OUT_IN = 9;
    // Driving into the top flower: facing it by this fraction of the way in.
    public static double FAST_FLOWER_TURN_DONE = 0.25; // 0.4 before the shot spot moved closer to the flower
    // Garden to the far shot spot: mecanum is fastest straight ahead, so the robot turns to
    // face where it's going by this fraction of the way, drives nose-first, and from the second
    // fraction on turns to the hive. NOSE_FIRST = false: turns slowly the whole way (old).
    public static boolean NOSE_FIRST = true;
    public static double NOSE_FIRST_FROM = 0.2, NOSE_FIRST_UNTIL = 0.85;
    public static double[] NOSE_GARDEN_BEND = {20, 80}; // GARDEN_TO_SHOT_BEND when nose-first
    // Far shots are taken this much farther from the hive (toward the flower), inches.
    // At 4 the robot's corner is ~2 in off the flower, so don't go much higher.
    public static double FAST_FAR_SHOT_FARTHER_IN = 4; // was 2
    // ...and this much to the side (toward our side wall): also farther from the hive, without getting
    // closer to the flower.
    public static double FAST_FAR_SHOT_SIDE_IN = 4;
    // Farther back than this, the lowered flower intake would hit the flower from the shot spot: then
    // it lowers while backing off to the line-up spot after the shot, instead of during the shot.
    public static double LOWER_AT_SHOT_MAX_IN = 2;
    // Extra intake time at each flower, on top of FLOWER_INTAKE_WAIT_SECONDS.
    public static double FAST_FLOWER_EXTRA_WAIT_SECONDS = 0.5;
    public static double FAST_FLOWER_LOWER_SECONDS = 0.4; // FLOWER_LOWER_SECONDS in the other autos

    // ---------- Getting unstuck (Red/Blue3TipGardenLastUnstuckLM3 only) ----------
    // Stuck = supposed to be driving, but moved less than STUCK_INCHES and turned less than STUCK_DEG in
    // STUCK_WINDOW_SECONDS (not checked in the first STUCK_MIN_SECONDS of a move).
    public static double STUCK_INCHES = 0.4, STUCK_DEG = 2, STUCK_WINDOW_SECONDS = 0.3, STUCK_MIN_SECONDS = 0.5;
    // Stopped this close to the end of a drive counts as there.
    public static double STUCK_CLOSE_ENOUGH_IN = 3;
    // Driving: back off this far, and this far sideways, for at most this long.
    public static double STUCK_BACK_IN = 4, STUCK_SIDE_IN = 3, STUCK_ADJUST_SECONDS = 0.5;
    // Flower: stopped more than FREE_SHORT_IN short of all the way in = stuck. Each try raises the servo
    // FREE_SERVO_RAISE more, backs off a moment, then pushes in while turning left and right.
    public static double FREE_SHORT_IN = 1, FREE_SERVO_RAISE = 0.08, FREE_BACK_SECONDS = 0.15, FREE_PUSH_SECONDS = 0.7;
    public static double FREE_POWER = 0.45, FREE_WIGGLE_DEG = 7, FREE_WIGGLE_SECONDS = 0.15;
    public static int FREE_TRIES = 2;

    // ---------- Red/BlueNewThreeTip only ----------
    // Seconds that must be left to start each part, or it's skipped for the push into the park zone.
    // The garden one is up to its last ball leaving; the push comes after it if there's still time.
    public static double NEW_GARDEN_SECONDS_NEEDED = 5;
    // Preloads didn't tip: partner's balls + top flower into the far cell instead, then push the partner.
    public static double NEW_RECOVER_SECONDS_NEEDED = 14, NEW_RECOVER_FLOWER_SECONDS_NEEDED = 5.5;
    public static double[] NEW_START_TO_PARTNER_BEND = {28, 25}, NEW_PARTNER_TO_FAR_BEND = {26, 105};
    // One curve from the 3rd tip spot onto the garden sweep line, facing the garden by this fraction of it.
    public static double[] NEW_GARDEN_BEND = {36, 15}, NEW_GARDEN_LINE_UP = {22, 11.5, 180};
    public static double NEW_GARDEN_TURN_DONE = 0.6;
    // HIVE_CHECK_SECONDS in the other autos. Every tip is seconds old by the time it's checked.
    public static double NEW_HIVE_CHECK_SECONDS = 0.45;
    // Farther than this from the shot spot (something was in the way): "no tags" says nothing about the
    // hive, so drive there once more before checking.
    public static double NEW_CHECK_NEAR_IN = 8;
    // From the far shot spot (PUSH_FROM_FAR_SECONDS_NEEDED in the other autos).
    public static double NEW_PUSH_FROM_FAR_SECONDS_NEEDED = 4.3;
    // This little time left: shoot as soon as it's roughly aimed, ready or not.
    public static double NEW_LAST_CALL_SECONDS = 1.3, NEW_LAST_CALL_AIM_DEG = 6;

    private Follower follower;
    private Limelight3A limelight;
    private HiveCamera camera;
    private final HiveTracker hive = new HiveTracker();
    private final AimController aim = new AimController();
    private final FlywheelController wheel = new FlywheelController();
    private final VolleyFeeder feeder = new VolleyFeeder();
    // Where the robot was: {time, x, y, heading}, oldest first (a picture is a little old when it arrives).
    private final ArrayDeque<double[]> trail = new ArrayDeque<>();
    private String shotNote = "none yet";
    private String finishNote = "";
    private String stuckNote = ""; // where it got stuck (unstick autos)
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
    private final ElapsedTime postShotTimer = new ElapsedTime();
    private boolean postShotFeeding = false;
    private double intakePower = 0;
    private double transferPower = 0;
    // True from the end of an intake until the next shot (see INTAKE_UNTIL_SHOT).
    private boolean keepIntaking = false;
    // True while a Shoot step is feeding balls.
    private boolean firing = false;
    // Firing boosts, used only when HybridFlywheel.ENABLED is false (old control).
    public static double AUTO_FIRE_FEEDFORWARD = 290;
    private final HybridFlywheel flywheelControl = volley(new HybridFlywheel(AUTO_FIRE_FEEDFORWARD));
    // First shot (preloads from the start) gets a stronger boost.
    public static double FIRST_SHOT_FIRE_FEEDFORWARD = 390;
    private final HybridFlywheel firstShotControl = volley(new HybridFlywheel(FIRST_SHOT_FIRE_FEEDFORWARD));

    // Autos use the flywheel's volley mode (hold near target, full power while firing).
    private static HybridFlywheel volley(HybridFlywheel control) {
        control.volleyMode = true;
        return control;
    }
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
            // tryGet: null instead of a crash if it isn't there (the tag checks are skipped then).
            limelight = hardwareMap.tryGet(Limelight3A.class, LimelightPositionLM1.LIMELIGHT_NAME);
        }
        if (limelight != null) {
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

        setUpShooting();
        buildRoute();
        follower.setPose(startPose());
    }

    private void setUpShooting() {
        if (fast() && limelight != null) {
            camera = new HiveCamera(limelight, alliance() == FieldLM1.Alliance.RED);
        }
    }

    private boolean fast() {
        return FAST_MODE && (gardenAndBothFlowers() || fastTwoFlowers());
    }

    // The 2xFlower autos (no garden): preloads, side flower + shot, top flower + shot, park.
    private boolean fastTwoFlowers() {
        return FAST_MODE && sideFlowerInsteadOfWall() && !useTagCheck();
    }

    @Override
    public void init_loop() {
        Pose s = startPose();
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Place robot at", "x %.0f, y %.0f, heading %.0f deg (back toward the hive)",
                s.x(), s.y(), Math.toDegrees(s.heading()));
        if (useTagCheck() || useHiveCheck()) {
            telemetry.addData("Limelight", limelightConnected() ? "connected"
                    : "NOT CONNECTED (tag checks will be skipped)");
        }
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
        if (fast()) {
            readTags();
        }
        intakePower = 0;
        // Before the preloads feed: slow reverse keeps the balls off the flywheel. Shoot overrides it.
        transferPower = stepIndex <= 0 ? PRELOAD_TRANSFER_POWER : TRANSFER_HOLD_POWER;
        firing = false;

        // Final limit: PARK_AT_SECONDS_LEFT left and not parking yet -> drop the rest of the route and
        // go park. If it was shooting, it keeps shooting on the way.
        // Not the 3 tip autos: the partner is in the way of that park (they check the time earlier).
        if (FORCE_PARK && !threeTip() && !finalPark && timeLeft() <= PARK_AT_SECONDS_LEFT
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
                if (finishNote.isEmpty() && stepIndex < steps.size() && steps.get(stepIndex).isPark) {
                    finishNote = String.format("%.1f s", now());
                }
                if (step instanceof Shoot) {
                    // Keep feeding while driving away, in case a ball didn't go.
                    postShotTimer.reset();
                    postShotFeeding = POST_SHOT_FEED_SECONDS > 0;
                }
            }
        }
        if (postShotFeeding) {
            if (postShotTimer.seconds() > (fast() ? FAST_POST_SHOT_FEED : POST_SHOT_FEED_SECONDS)) {
                postShotFeeding = false;
            } else {
                transferPower = TRANSFER_FEED_POWER;
                intakePower = INTAKE_FIRE_POWER;
                firing = true;
            }
        }

        HybridFlywheel control = stepIndex <= 0 ? firstShotControl : flywheelControl;
        launcherVoltage.update();
        double actual = launcher.getVelocity();
        boolean teleopWheel = fast() && stepIndex > 0;
        int commanded;
        if (teleopWheel) {
            commanded = runWheel(actual);
        } else {
            commanded = control.drive(launcher, launcherVoltage, (int) Math.round(flywheelTarget), actual, firing);
        }
        // 3 tip autos: not while lining up the preloads (it still runs while they feed).
        boolean wholeAuto = INTAKE_WHOLE_AUTO && !(threeTip() && stepIndex <= 0);
        if ((keepIntaking || wholeAuto) && intakePower == 0) {
            intakePower = INTAKE_POWER;
        }
        // Intaking (not shooting): transfer in reverse at 50%, like the teleop. Not before the
        // preload shot, so the preloads aren't pushed back out.
        if (intakePower != 0 && !firing && stepIndex > 0) {
            transferPower = TRANSFER_INTAKE_POWER;
        }
        intake.setPower(intakePower);
        transfer.setPower(transferPower);

        // Hand the position to the teleop (Red/BlueTeleopLM3).
        Pose p = follower.pose();
        PoseStorage.save(p, alliance());

        telemetry.addData("Step", "%d/%d  %s", Math.min(stepIndex + 1, steps.size()), steps.size(), stepName);
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Route", routeNote);
        if (unstick()) {
            telemetry.addData("Stuck", stuckNote.isEmpty() ? "never" : stuckNote);
        }
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Flywheel", "target %.0f, actual %.0f ticks/s", flywheelTarget, actual);
        telemetry.addData("Flywheel control", teleopWheel ? wheel.mode().toString() : control.status());
        if (fast()) {
            telemetry.addData("Hive", hive.status());
            telemetry.addData("Last shot", shotNote);
            telemetry.addData("Route finished", finishNote.isEmpty() ? "not yet" : finishNote);
        }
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

    // ---------- Shooting like the LM3 teleop (fast mode) ----------

    private double now() {
        return autoTimer.seconds();
    }

    private double[] robot() {
        Pose p = follower.pose();
        return new double[]{p.x(), p.y(), p.heading()};
    }

    private void readTags() {
        double[] r = robot();
        trail.addLast(new double[]{now(), r[0], r[1], r[2]});
        while (now() - trail.peekFirst()[0] > 0.5) {
            trail.removeFirst();
        }
        if (camera == null) {
            return;
        }
        List<HiveTracker.Tag> tags = camera.newTags();
        if (!tags.isEmpty()
                && Math.abs(Math.toDegrees(follower.velocity().omega)) <= TeleopLM3.MAX_BLUR_DEG_S) {
            double taken = now() - camera.age();
            double[] then = trail.peekLast();
            for (double[] t : trail) {
                if (t[0] <= taken) then = t;
            }
            hive.addFrame(tags, new double[]{then[1], then[2], then[3]}, 0, taken);
        }
    }

    // The middle of a cell's tags: they're a bit closer to the hive's middle than its opening.
    private static double tagDistance(Pose from, Pose cell) {
        double out = cell.y() > FieldLM1.CENTER ? HiveTracker.OPENING_OUT_IN : -HiveTracker.OPENING_OUT_IN;
        return Math.hypot(cell.x() - from.x(), cell.y() - out - from.y());
    }

    // Tags seen lately, and they're this cell's (not the other cell's from before).
    private boolean tagsShow(Pose cell) {
        double[] r = robot();
        if (!hive.usable(now(), TAG_REMEMBER_SECONDS)) {
            return false;
        }
        double fieldDirection = Math.atan2(cell.y() - r[1], cell.x() - r[0]);
        return Math.abs(Math.toDegrees(wrap(hive.direction(r) - fieldDirection))) <= TAG_AGREE_DEG
                && Math.abs(hive.tagDistance(r) - tagDistance(follower.pose(), cell)) <= TAG_AGREE_IN;
    }

    // The teleop's flywheel speed for this distance to the tags.
    private static double teleopSpeed(double distance) {
        double speed = FlywheelSpeedModel.velocityForDistance(distance)
                + BasicTeleopLM1.TELEOP_SHOT_TRIM_TPS + FAST_SPEED_TRIM;
        return Math.max(0, Math.min(BasicTeleopLM1.LAUNCHER_MAX_VELOCITY, speed));
    }

    // The same for a shot at `cell`: the far cell gets FAR_SPEED_TRIM on top.
    private double cellSpeed(Pose cell, double distance) {
        boolean far = cell.distance(cell(FINAL_SHOT_AUDIENCE_CELL)) < 1;
        return Math.min(BasicTeleopLM1.LAUNCHER_MAX_VELOCITY, teleopSpeed(distance) + (far ? FAR_SPEED_TRIM : 0));
    }

    // Heading that points the shooter at the cell: from the tags, or else from the odometry.
    private double shotHeading(Pose cell) {
        double[] r = robot();
        double direction = tagsShow(cell) ? hive.direction(r) : Math.atan2(cell.y() - r[1], cell.x() - r[0]);
        return wrap(direction + Math.PI + Math.toRadians(OdometryAimTeleop.AIM_OFFSET_DEG));
    }

    // Same motor control as the teleop. Returns the speed asked for.
    private int runWheel(double actual) {
        if (launcher.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (!firing && !finalPark) {
            // Between shots: already spin at the next shot's speed.
            for (int i = stepIndex; i < steps.size(); i++) {
                if (steps.get(i) instanceof TagShoot) {
                    flywheelTarget = ((TagShoot) steps.get(i)).speed();
                    break;
                }
            }
        }
        int target = (int) Math.round(flywheelTarget);
        double power = wheel.update(now(), target, actual, launcherVoltage.voltage(), firing, !firing);
        if (actual > BasicTeleopLM1.LAUNCHER_MAX_VELOCITY) {
            power = Math.min(0, power);
        }
        launcher.setPower(power);
        feeder.update(wheel, actual, now());
        if (feeder.feeding()) {
            transferPower = feeder.push() ? TRANSFER_FEED_POWER : 0;
        }
        return target;
    }

    // Replace everything that's left of the route with a straight drive to PARK (no turning).
    private void startFinalPark() {
        finalPark = true;
        routeNote += String.format(" | %.1f s left: parking now", timeLeft());
        if (steps.get(stepIndex) instanceof Shoot) {
            // Mid-shot: keep feeding while driving, like after a normal shot.
            postShotTimer.reset();
            postShotFeeding = true;
            feeder.stop();
        }
        while (steps.size() > stepIndex) {
            steps.remove(steps.size() - 1);
        }
        stepStarted = false;
        if (!postShotFeeding) {
            flywheelTarget = 0;
        }
        keepIntaking = false;
        flowerServo.setPosition(BasicTeleopLM1.FLOWER_UP_POSITION);
        Pose park = pose(parkSpot());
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
        Pose preloadCell = cell(SHOT_AUDIENCE_CELL);
        Shoot preloads = new Shoot("Shoot preloads from start", preloadCell, PRELOAD_MIN_SPIN_UP_SECONDS)
                .feed(PRELOAD_FEED_SECONDS).aimOffset(PRELOAD_AIM_OFFSET_DEG).speedTrim(PRELOAD_SPEED_TRIM);
        if (startAtGarden()) {
            Pose spot = preloadSpot();
            preloads.spot = spot;
            // Same preload speed as from START, changed only by what the teleop's table says the
            // different distance needs.
            preloads.speedTrim(PRELOAD_SPEED_TRIM + FlywheelSpeedModel.velocityForDistance(tagDistance(spot, preloadCell))
                    - FlywheelSpeedModel.velocityForDistance(tagDistance(pose(START), preloadCell)));
        }
        steps.add(preloads);
        if (useTagCheck()) {
            steps.add(new CheckPreloadCellTags("Watch preload cell tags"));
        } else {
            routeNote = "normal route (no tag check)";
            addNormalRoute();
        }
    }

    /*
     * false: start at START. true (Red/Blue2TipAuto): start at GARDEN_START, shoot the preloads
     * just off the wall there, then the garden intake.
     */
    protected boolean startAtGarden() {
        return START_BY_GARDEN && fast() && gardenAndBothFlowers();
    }

    // Where the preloads are shot from (before turning to the cell).
    private Pose preloadSpot() {
        return startAtGarden() ? besideGardenSpot() : pose(START);
    }

    // Beside the garden, off the wall. The 3 tip autos shoot the 3rd tip from here wherever they
    // start, because it's closer to the partner and the side flower than START.
    private Pose besideGardenSpot() {
        return pose(new double[]{GARDEN_START[0], GARDEN_START[1] + GARDEN_SHOT_OFF_WALL_IN, GARDEN_START[2]});
    }

    protected Pose startPose() {
        return pose(startAtGarden() ? GARDEN_START : START);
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
     * true (Red/Blue2TipAuto): garden intake first (like RedAutoLM1), then
     * the hive check at the far shot spot, then BOTH flowers: top flower + shot, then the side
     * flower + shot. Use with sideFlowerInsteadOfWall() = false and useHiveCheck() = true.
     */
    protected boolean gardenAndBothFlowers() {
        return false;
    }

    // true: park on the right half of the park zone (as our drivers see it), false: the left half.
    // The right half is the side-flower end: every auto but the 2Tip ones (they pick their own).
    protected boolean parkOnRight() {
        return true;
    }

    private double[] parkSpot() {
        return parkOnRight() ? PARK_RIGHT : PARK;
    }

    // Top flower shot spot, already turned to the far cell (with the shooter tilt).
    private Pose farShotAimedPose() {
        if (fast()) {
            double[] spot = topFlowerBackOut();
            double h = Math.toRadians(spot[2]);
            return aimedAtFarCell(farther(new double[]{spot[0] + FLOWER_PRE_BACK_OUT_IN * Math.cos(h),
                    spot[1] + FLOWER_PRE_BACK_OUT_IN * Math.sin(h), spot[2]}));
        }
        return aimedAtFarCell(topFlowerShotPose());
    }

    // Fast mode: the first far shot spot is far enough from the flower to lower the intake there.
    private boolean lowerAtShot() {
        return fast() && FAST_FAR_SHOT_FARTHER_IN <= LOWER_AT_SHOT_MAX_IN;
    }

    // Fast mode: a far shot spot moved FAST_FAR_SHOT_FARTHER_IN away from the hive.
    private Pose farther(double[] spot) {
        double h = Math.toRadians(spot[2]);
        return pose(new double[]{spot[0] + FAST_FAR_SHOT_FARTHER_IN * Math.cos(h) - FAST_FAR_SHOT_SIDE_IN,
                spot[1] + FAST_FAR_SHOT_FARTHER_IN * Math.sin(h), spot[2]});
    }

    // true (Red/Blue3TipAutoLM3, Red/Blue3TipGardenLastLM3): the 3 tip route, see PARTNER_LINE_UP.
    protected boolean threeTip() {
        return false;
    }

    // true (Red/Blue3TipGardenLastUnstuckLM3): notice when the robot is stuck and get out of it.
    protected boolean unstick() {
        return false;
    }

    // true (Red/BlueNewThreeTip): the garden last route with more backup plans, see NEW_....
    protected boolean newThreeTip() {
        return false;
    }

    private double hiveCheckSeconds() {
        return newThreeTip() ? NEW_HIVE_CHECK_SECONDS : HIVE_CHECK_SECONDS;
    }

    // At a hive check but not at its shot spot: go there and check again (once). True if it does.
    private boolean goBackToSpot(Step check, Pose spot) {
        if (!newThreeTip() || check.name.endsWith(" (again)") || follower.pose().distance(spot) <= NEW_CHECK_NEAR_IN) {
            return false;
        }
        routeNote += String.format(" | %.1f s: not at the shot spot, trying again", autoTimer.seconds());
        Drive drive = new Drive("Back to the shot spot", spot, null, false, null);
        if (check instanceof CheckFarCellTags) {
            addNext(drive, new CheckFarCellTags(check.name + " (again)", ((CheckFarCellTags) check).cell));
        } else {
            addNext(drive, new CheckThirdTipReady(check.name + " (again)"));
        }
        return true;
    }

    // The Limelight is connected but hasn't seen one hive tag all auto, not even while aiming the
    // preloads: it's blocked or on the wrong pipeline, so "no tags" says nothing about the hive.
    private boolean cameraBlind() {
        return newThreeTip() && !hive.everSeen();
    }

    // Do this right after the current step.
    private void addNext(Step... next) {
        steps.addAll(stepIndex + 1, Arrays.asList(next));
    }

    // Red/Blue3TipGardenLastLM3: 2nd tip = side flower + top flower, 3rd tip = partner's balls + garden.
    private boolean gardenLast() {
        return threeTip() && fastTwoFlowers();
    }

    // Where the first far shot is taken. Fast mode: the spot it goes into the top flower from, so
    // the flower intake can lower during the shot and there's no backing out afterwards.
    private Pose firstFarPose() {
        return fast() ? aimedAtFarCell(farther(topFlowerBackOut())) : farShotAimedPose();
    }

    private Pose aimedAtFarCell(Pose spot) {
        Pose aimed = aimPose(spot, cell(FINAL_SHOT_AUDIENCE_CELL));
        return new Pose(aimed.x(), aimed.y(), wrap(aimed.heading() + Math.toRadians(FAR_SHOT_AIM_OFFSET_DEG)));
    }

    // Tag gone: the original route. Intake, up the side to the final shot, top flower, shoot, park.
    private void addNormalRoute() {
        if (fastTwoFlowers()) {
            addFlowerGrab("side flower", SIDE_FLOWER_NEAR, null, SIDE_FLOWER_INTAKE,
                    SIDE_FLOWER_BACK_UP_IN + SIDE_FLOWER_EXTRA_BACK_UP_IN, SIDE_LOWER_FROM_START_IN);
        } else {
            addFirstIntake();
        }

        Pose finalCell = cell(FINAL_SHOT_AUDIENCE_CELL);
        if (fastTwoFlowers()) {
            Drive toFarShot = new Drive("Side flower to the top flower shot spot", firstFarPose(),
                    point(threeTip() ? PARTNER_SIDE_BEND : SIDE_TO_SHOT_BEND), false, null, LONG_DRIVE_TIMEOUT);
            if (threeTip()) {
                toFarShot.bend2 = point(PARTNER_SIDE_BEND_2);
            }
            steps.add(toFarShot);
        } else if (gardenAndBothFlowers()) {
            // Garden + 2 flowers: one curve from the garden straight to the top flower shot spot,
            // turning to the far cell on the way. Check the hive and shoot there.
            Drive toFarShot = new Drive("Garden to the top flower shot spot", firstFarPose(),
                    point(threeTip() ? PARTNER_GARDEN_BEND
                            : fast() && NOSE_FIRST ? NOSE_GARDEN_BEND : GARDEN_TO_SHOT_BEND), false, null,
                    LONG_DRIVE_TIMEOUT).noseFirst();
            if (threeTip()) {
                toFarShot.bend2 = point(PARTNER_GARDEN_BEND_2);
            }
            steps.add(toFarShot);
        } else {
            steps.add(new Drive("Path 3 (back up the side)", pose(POINT_3), null, false, null).passThrough());
            steps.add(new Drive("Path 4 (up the side)", pose(POINT_4), null, false, null));
            steps.add(new Drive("Path 5 (to final shot)", finalShotPose(), point(PATH_5_BEND), false, null));
        }
        if (useHiveCheck()) {
            // Picks addFarShotRoute() (tipped up) or addCrossMiddleRoute() (not tipped).
            steps.add(new CheckFarCellTags("Check far cell is tipped up", finalCell));
        } else {
            addFarShotRoute(SHOT_2_MIN_SPIN_UP_SECONDS);
        }
    }

    // From the final shot spot: shoot the far cell, top flower, shoot again, park.
    protected void addFarShotRoute(double firstShotMinSpinUp) {
        if (gardenAndBothFlowers() || fastTwoFlowers()) {
            addGardenFlowersRoute();
            return;
        }
        Pose finalCell = cell(FINAL_SHOT_AUDIENCE_CELL);
        // Shoot turns in place so the back points straight at the cell, then fires.
        steps.add(farShot("Final shot", finalCell));

        // Top flower intake, then back to the same shot spot.
        addFlowerIntake("top flower", FLOWER_APPROACH, FLOWER_INTAKE, FLOWER_BACK_UP_IN);
        steps.add(new Drive("Back to shot spot", finalShotPose(), null, false, null));
        steps.add(farShot("Flower shot", finalCell));

        addParkFromFarShot();
    }

    // Not the 2Tip autos: far cell shot with the 2Tip autos' far shot speed, aim and timing.
    private Shoot farShot(String name, Pose farCell) {
        return new Shoot(name, farCell, LATER_SHOT_MIN_SPIN_UP_SECONDS).feed(FAR_FEED_SECONDS)
                .aimOffset(FAR_SHOT_AIM_OFFSET_DEG).speedTrim(FLOWER_SPOT_SPEED_TRIM);
    }

    // Not the 2Tip autos: back at START, shoot the preload cell with the preloads' speed and aim.
    private Shoot startSpotShot(String name) {
        if (fast()) {
            return preloadCellShot(name);
        }
        return new Shoot(name, cell(SHOT_AUDIENCE_CELL), LATER_SHOT_MIN_SPIN_UP_SECONDS).feed(PRELOAD_FEED_SECONDS)
                .aimOffset(PRELOAD_AIM_OFFSET_DEG).speedTrim(PRELOAD_SPEED_TRIM);
    }

    // Park from the far shot spot, around the top flower, keeping the same heading.
    private void addParkFromFarShot() {
        steps.add(new Drive("Park (clear of the flower)", pose(PARK_VIA), null, false, null).passThrough().park());
        steps.add(new Drive("Park", pose(parkSpot()), null, false, null).park());
    }

    /*
     * Garden + 2 flowers, far cell tipped up (already at the far shot spot, aimed):
     * shoot the garden balls (at most 4 may be held, rule G407), top flower and shoot again, then
     * (only with SIDE_FLOWER_TRIP) side flower, back up the side, shoot the far cell. Park. The flower intake is only down at the flowers.
     * The far-side shots feed for FAR_FEED_SECONDS.
     */
    private void addGardenFlowersRoute() {
        Pose farCell = cell(FINAL_SHOT_AUDIENCE_CELL);
        // Already at the top flower shot spot (see addNormalRoute): shoot, then straight into
        // the flower from here (no separate approach drive).
        if (fast()) {
            TagShoot shot = new TagShoot("Far cell shot (top flower shot spot)", farCell, firstFarPose());
            if (lowerAtShot()) {
                shot.lowerFlower = TOP_FLOWER_DOWN_POSITION;
            }
            steps.add(shot);
        } else {
            steps.add(farSpotShot("Far cell shot (top flower shot spot)", farCell));
        }

        // Back out a bit from the shot spot first, then go in (straight in from the shot spot was
        // too close to the flower). The flower intake lowers as it backs out, and lifts again on
        // the way out of the flower, before the shot.
        addFlowerGrab("top flower", topFlowerBackOut(), null, FLOWER_INTAKE, FLOWER_SHOT_BACK_UP_IN, 0);
        Shoot flowerShot = farSpotShot("Top flower shot (from the flower)", farCell);
        if (flowerShot instanceof TagShoot) {
            ((TagShoot) flowerShot).spotInches = FLOWER_SPOT_INCHES;
        }
        steps.add(flowerShot);
        if (threeTip()) {
            addPartnerRoute();
            return;
        }
        if (fastTwoFlowers() || !SIDE_FLOWER_TRIP) {
            addParkDirect(null);
            return;
        }

        // One curve to the side flower, between the hive frame and the park zone, turning to face
        // the red wall. The flower intake is up for most of it and lowers near the end; it lifts
        // again coming out of the flower and stays up for the rest of the auto.
        addFlowerGrab("side flower", SIDE_FLOWER_NEAR, SHOT_TO_SIDE_BEND, SIDE_FLOWER_INTAKE,
                SIDE_FLOWER_BACK_UP_IN + SIDE_FLOWER_EXTRA_BACK_UP_IN, SIDE_LOWER_AFTER_IN);

        // Same spot as the first two far shots (just below the top flower), one curve.
        steps.add(new Drive("Side flower to the top flower shot spot", farShotAimedPose(),
                point(SIDE_TO_SHOT_BEND), false, null, LONG_DRIVE_TIMEOUT));
        steps.add(farSpotShot("Side flower shot (top flower shot spot)", farCell));
        addParkDirect(null);
    }

    // 2Tip autos: a shot at the far cell from the top flower shot spot.
    private Shoot farSpotShot(String name, Pose farCell) {
        if (fast()) {
            return new TagShoot(name, farCell, farShotAimedPose());
        }
        return new Shoot(name, farCell, LATER_SHOT_MIN_SPIN_UP_SECONDS).feed(FAR_FEED_SECONDS)
                .aimOffset(FAR_SHOT_AIM_OFFSET_DEG).speedTrim(FLOWER_SPOT_SPEED_TRIM);
    }

    // 2Tip autos, far cell not tipped: a shot at the preload cell from START.
    private Shoot preloadCellShot(String name) {
        Pose preloadCell = cell(SHOT_AUDIENCE_CELL);
        return fast() ? new TagShoot(name, preloadCell, pose(START))
                : new Shoot(name, preloadCell, LATER_SHOT_MIN_SPIN_UP_SECONDS);
    }

    /*
     * One jiggle at the flower (intake on): back out FLOWER_JIGGLE_IN, then slowly push back in.
     * intake is the red-side intake point, h its heading (radians).
     */
    private void addFlowerJiggle(String label, double[] intake, double h) {
        addFlowerJiggle(label, intake, h, FLOWER_SLOW_PUSH_IN);
    }

    // Jiggle: twist the robot a little left, then right, then back to straight, intake running.
    // (push is unused now; kept so the callers don't change.)
    private void addFlowerJiggle(String label, double[] intake, double h, double push) {
        if (FLOWER_JIGGLE_DEG <= 0) {
            return;
        }
        double base = pose(intake).heading(); // this alliance's heading at the flower
        double d = Math.toRadians(FLOWER_JIGGLE_DEG);
        steps.add(new Twist("Jiggle left (" + label + ")", wrap(base + d)));
        steps.add(new Twist("Jiggle right (" + label + ")", wrap(base - d)));
        if (!fast()) {
            steps.add(new Twist("Jiggle back straight (" + label + ")", base)); // the back-out straightens it
        }
    }

    private static double flowerDownPosition(double[] intake) {
        return intake == FLOWER_INTAKE ? TOP_FLOWER_DOWN_POSITION : BasicTeleopLM1.FLOWER_DOWN_POSITION;
    }

    // FLOWER_PRE_BACK_OUT_IN farther back from the top flower than the shot spot (field point).
    protected double[] topFlowerBackOut() {
        double backUp = FLOWER_SHOT_BACK_UP_IN + (TIME_SAVERS ? EXTRA_BACK_UP_IN : 0) + FLOWER_PRE_BACK_OUT_IN;
        double back = FLOWER_SLOW_PUSH_IN - backUp;
        double h = Math.toRadians(FLOWER_INTAKE[2]);
        return new double[]{FLOWER_INTAKE[0] + back * Math.cos(h), FLOWER_INTAKE[1] + back * Math.sin(h),
                FLOWER_INTAKE[2]};
    }

    // Top flower shot spot: where the robot ends up after backing out of the top flower.
    protected Pose topFlowerShotPose() {
        double backUp = FLOWER_SHOT_BACK_UP_IN + (TIME_SAVERS ? EXTRA_BACK_UP_IN : 0);
        double back = FLOWER_SLOW_PUSH_IN - backUp;
        double h = Math.toRadians(FLOWER_INTAKE[2]);
        return pose(new double[]{FLOWER_INTAKE[0] + back * Math.cos(h), FLOWER_INTAKE[1] + back * Math.sin(h),
                FLOWER_INTAKE[2]});
    }

    /*
     * Garden + 2 flowers flower intake: drive to the approach (curving past bend, null = straight), lowering the flower intake once it
     * has driven lowerAfterIn, drive in, slow push, jiggle while intaking, back out backUpIn,
     * lifting the flower intake on the way out (once its tip is clear of the flower).
     */
    private void addFlowerGrab(String label, double[] approach, double[] bend, double[] intake,
                               double backUpIn, double lowerAfterIn) {
        if (TIME_SAVERS) {
            backUpIn += EXTRA_BACK_UP_IN;
        }
        double h = Math.toRadians(intake[2]);
        double back = FLOWER_SLOW_PUSH_IN - backUpIn; // net move along the heading
        double[] backPoint = {intake[0] + back * Math.cos(h), intake[1] + back * Math.sin(h), intake[2]};

        boolean alreadyThere = lowerAtShot() && intake == FLOWER_INTAKE; // it shot from there, intake down
        if (!alreadyThere) {
            steps.add(new Drive("Drive to " + label, pose(approach), bend == null ? null : point(bend), false, null,
                    LONG_DRIVE_TIMEOUT).flowerServoAfter(lowerAfterIn, flowerDownPosition(intake)));
        }
        // Normally already done by now: only waits if it's still tipping down.
        steps.add(new ServoSettle("Let flower intake finish tipping", fast() ? FAST_FLOWER_LOWER_SECONDS : FLOWER_LOWER_SECONDS));
        Drive in = new Drive("Intake " + label + " (forward)", pose(intake), null, true, null);
        if (alreadyThere) {
            in.turnDoneAt = FAST_FLOWER_TURN_DONE;
        }
        in.flower = intake;
        steps.add(in);
        // 2Tip autos: FLOWER_GRAB_EXTRA_IN deeper than the usual push. The back-out still ends at
        // the same spot (so the shot spot doesn't move).
        double push = FLOWER_SLOW_PUSH_IN + (intake == SIDE_FLOWER_INTAKE ? SIDE_FLOWER_GRAB_EXTRA_IN : FLOWER_GRAB_EXTRA_IN);
        SlowPush slowPush = new SlowPush("Slow push into " + label, push, FLOWER_SLOW_POWER, FLOWER_SLOW_TIMEOUT);
        slowPush.flower = intake;
        steps.add(slowPush);
        // Jiggles the whole time it's in the flower (it used to wait first, then jiggle once).
        steps.add(new Jiggle("Jiggle in " + label, pose(intake).heading(),
                FLOWER_JIGGLE_SECONDS + FLOWER_INTAKE_WAIT_SECONDS + (!fast() ? 0 : threeTip() && !gardenLast() && intake == SIDE_FLOWER_INTAKE
                        ? THREE_TIP_SIDE_EXTRA_WAIT_SECONDS : FAST_FLOWER_EXTRA_WAIT_SECONDS)));
        Drive backOut = new Drive("Back out " + backUpIn + " in", pose(backPoint), null, true, null)
                .flowerServoAfter(FLOWER_LIFT_AFTER_IN, BasicTeleopLM1.FLOWER_UP_POSITION);
        if (fast()) {
            backOut.endAfterIn = Math.max(FAST_BACK_OUT_IN, FLOWER_LIFT_AFTER_IN);
        }
        backOut.flower = intake;
        backOut.outOfFlower = true;
        steps.add(backOut);
        steps.add(new KeepIntaking());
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
        steps.add(gardenAndBothFlowers()
                ? preloadCellShot("Shoot preload cell")
                : startSpotShot("Shoot preload cell"));
        if (gardenAndBothFlowers()) {
            // Far cell wasn't tipped, so the top flower is skipped; the side flower is close to
            // the start, so grab it and shoot the preload cell again from START.
            addFlowerGrab("side flower", SIDE_FLOWER_NEAR, null, SIDE_FLOWER_INTAKE,
                    SIDE_FLOWER_BACK_UP_IN + SIDE_FLOWER_EXTRA_BACK_UP_IN, SIDE_LOWER_FROM_START_IN);
            steps.add(new Drive("Back to start", pose(START), null, false, null));
            steps.add(preloadCellShot("Side flower shot (preload cell)"));
            if (threeTip()) {
                addPushPartner(); // the partner is in the way of the usual park
                return;
            }
            // Not straight: the straight line cuts the corner of the hive frame.
            addParkDirect(parkOnRight() ? START_TO_PARK_RIGHT_BEND : START_TO_PARK_LEFT_BEND);
            return;
        }
        if (newThreeTip()) {
            addRecoverRoute();
            return;
        }
        if (gardenLast()) {
            addGardenLast(false);
            return;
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
            steps.add(startSpotShot("Shoot same cell again"));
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
                steps.add(farShot("Far cell shot", finalCell));
                addParkFromFarShot();
            }));
        }));
    }

    // 3 tip autos, after the far shots.
    private void addPartnerRoute() {
        steps.add(new Decide("Time check: partner's balls?", () -> {
            if (timeLeft() < PARTNER_BALLS_SECONDS_NEEDED) {
                routeNote += String.format(" | %.1f s left: skipped the partner's balls", timeLeft());
                if (newThreeTip()) {
                    addPushPartner(point(FAR_TO_PUSH_BEND), point(FAR_TO_PUSH_BEND_2)); // around the partner
                } else {
                    addPushPartner();
                }
                return;
            }
            addPartnerIntake(PARTNER_LINE_UP_BEND);
            addDriveToPreloadSpot(point(PARTNER_TO_SPOT_BEND));
            // Picks addThirdTipRoute() (preload cell ready) or addFinishSecondTipRoute() (not ready).
            steps.add(new CheckThirdTipReady("Check the 3rd tip is ready"));
        }));
    }

    // Take the partner's 4 preloads and back off, ready to turn.
    private void addPartnerIntake(double[] bend) {
        Drive lineUp = new Drive("To the partner's balls", pose(PARTNER_LINE_UP), point(bend),
                true, null, LONG_DRIVE_TIMEOUT);
        lineUp.turnDoneAt = PARTNER_TURN_DONE;
        steps.add(lineUp);
        steps.add(new Drive("Into the partner's balls", pose(PARTNER_INTAKE), null, true, null,
                PARTNER_INTAKE_TIMEOUT).speed(PARTNER_INTAKE_SPEED).endWhenStopped());
        steps.add(new Wait("Intake partner's balls (wait)", PARTNER_INTAKE_WAIT_SECONDS, true));
        steps.add(new KeepIntaking());
        Drive back = new Drive("Back off the partner", pose(new double[]{PARTNER_LINE_UP[0] + 4,
                PARTNER_LINE_UP[1], PARTNER_LINE_UP[2]}), null, true, null);
        back.endAfterIn = PARTNER_BACK_OFF_IN;
        steps.add(back);
    }

    /*
     * New three tip, preloads didn't tip the hive: the side flower's balls just went into the preload
     * cell instead (1st tip). For the 2nd tip: partner's balls + far shot, top flower + far shot.
     * Then push the partner in.
     */
    private void addRecoverRoute() {
        steps.add(new Decide("Time check: still get the 2nd tip?", () -> {
            if (timeLeft() < NEW_RECOVER_SECONDS_NEEDED) {
                routeNote += String.format(" | %.1f s left: no 2nd tip", timeLeft());
                addPushPartner();
                return;
            }
            Pose farCell = cell(FINAL_SHOT_AUDIENCE_CELL);
            addPartnerIntake(NEW_START_TO_PARTNER_BEND);
            steps.add(new Drive("Partner to the far shot spot", firstFarPose(), point(NEW_PARTNER_TO_FAR_BEND),
                    false, null, LONG_DRIVE_TIMEOUT));
            steps.add(new TagShoot("Partner's balls shot (far cell)", farCell, firstFarPose()));
            steps.add(new Decide("Time check: top flower?", () -> {
                if (timeLeft() < NEW_RECOVER_FLOWER_SECONDS_NEEDED) {
                    routeNote += String.format(" | %.1f s left: skipped the top flower", timeLeft());
                    addParkFromFarSpot();
                    return;
                }
                addFlowerGrab("top flower", topFlowerBackOut(), null, FLOWER_INTAKE, FLOWER_SHOT_BACK_UP_IN, 0);
                steps.add(farSpotShot("Top flower shot (from the flower)", farCell));
                steps.add(new Decide("Time check: push the partner?", this::addParkFromFarSpot));
            }));
        }));
    }

    // From the far shot spot: push the partner in, or only park ourselves if that takes too long.
    private void addParkFromFarSpot() {
        if (timeLeft() < (newThreeTip() ? NEW_PUSH_FROM_FAR_SECONDS_NEEDED : PUSH_FROM_FAR_SECONDS_NEEDED)) {
            routeNote += String.format(" | %.1f s left: parking without the partner", timeLeft());
            steps.add(new Drive("Park (above the partner)", pose(PARK_ABOVE_PARTNER), null, false, null).park());
            return;
        }
        addPushPartner(point(FAR_TO_PUSH_BEND), point(FAR_TO_PUSH_BEND_2));
    }

    // Preload cell is up: shoot the partner's balls, side flower, shoot again, push the partner in.
    private void addThirdTipRoute() {
        addPreloadSpotShot("Partner's balls shot (preload spot)");
        if (newThreeTip()) {
            steps.add(new Decide("Time check: garden?", () -> {
                if (timeLeft() < NEW_GARDEN_SECONDS_NEEDED) {
                    routeNote += String.format(" | %.1f s left: skipped the garden", timeLeft());
                    addPushPartner();
                } else {
                    addGardenLast(true);
                }
            }));
            return;
        }
        if (gardenLast()) {
            addGardenLast(true);
            return;
        }
        steps.add(new Decide("Time check: side flower?", () -> {
            if (timeLeft() < SIDE_FLOWER_SECONDS_NEEDED) {
                routeNote += String.format(" | %.1f s left: skipped the side flower", timeLeft());
                addPushPartner();
                return;
            }
            addFlowerGrab("side flower", SIDE_FLOWER_NEAR, null, SIDE_FLOWER_INTAKE,
                    SIDE_FLOWER_BACK_UP_IN + SIDE_FLOWER_EXTRA_BACK_UP_IN, SIDE_LOWER_FROM_PRELOAD_SPOT_IN);
            steps.add(new Decide("Time check: side flower shot?", () -> {
                if (timeLeft() < SIDE_SHOT_SECONDS_NEEDED) {
                    routeNote += String.format(" | %.1f s left: skipped the side flower shot", timeLeft());
                } else {
                    addDriveToPreloadSpot(null);
                    addPreloadSpotShot("Side flower shot (preload spot)");
                }
                addPushPartner();
            }));
        }));
    }

    // Garden last autos: garden, shoot it from beside the garden, push the partner in.
    private void addGardenLast(boolean fromBeside) {
        addGardenIntake(fromBeside);
        steps.add(new Drive("Garden to the 3rd tip spot", thirdTipSpot(), null, false, null, LONG_DRIVE_TIMEOUT));
        addPreloadSpotShot("Garden shot (3rd tip spot)");
        addPushPartner();
    }

    // Preload cell isn't up, so the far cell still needs balls: take the partner's balls there.
    private void addFinishSecondTipRoute() {
        if (timeLeft() < BACK_AROUND_SECONDS_NEEDED) {
            routeNote += String.format(" | %.1f s left: no time to go back around", timeLeft());
            addPushPartner();
            return;
        }
        Pose spot = firstFarPose();
        Drive around = new Drive("Back around to the far shot spot", spot, point(BACK_AROUND_BEND), false, null,
                LONG_DRIVE_TIMEOUT);
        around.bend2 = point(BACK_AROUND_BEND_2);
        steps.add(around.noseFirst());
        steps.add(new TagShoot("Finish the 2nd tip (far cell)", cell(FINAL_SHOT_AUDIENCE_CELL), spot));
        steps.add(new Decide("Time check: push the partner?", this::addParkFromFarSpot));
    }

    // The 3rd tip spot, aimed at the preload cell.
    private Pose thirdTipSpot() {
        Pose aimed = aimPose(besideGardenSpot(), cell(SHOT_AUDIENCE_CELL));
        return new Pose(aimed.x(), aimed.y(), wrap(aimed.heading() + Math.toRadians(PRELOAD_AIM_OFFSET_DEG)));
    }

    // Drive to the preload spot, turning to the preload cell on the way.
    private void addDriveToPreloadSpot(Pose bend) {
        steps.add(new Drive("To the preload spot", thirdTipSpot(), bend, false, null, LONG_DRIVE_TIMEOUT).noseFirst());
    }

    private void addPreloadSpotShot(String name) {
        steps.add(new TagShoot(name, cell(SHOT_AUDIENCE_CELL), thirdTipSpot()));
    }

    // Get behind the partner, then push it into the park zone with our back.
    private void addPushPartner() {
        addPushPartner(point(PUSH_BEND), null);
    }

    private void addPushPartner(Pose bend, Pose bend2) {
        steps.add(new FlowerServo("Lift flower intake (parking)", BasicTeleopLM1.FLOWER_UP_POSITION, 0));
        Drive behind = new Drive("Park: get behind the partner", pose(PUSH_LINE_UP), bend, false, null,
                LONG_DRIVE_TIMEOUT);
        behind.bend2 = bend2;
        steps.add(behind.park());
        steps.add(new PushPartner());
    }

    // Garden + 2 flowers: straight from the last shot into PARK (shortest path; the line clears the
    // hive and the flowers from both shot spots). Flower intake lifts on the way.
    private void addParkDirect(double[] bend) {
        steps.add(new FlowerServo("Lift flower intake (parking)", BasicTeleopLM1.FLOWER_UP_POSITION, 0));
        steps.add(new Drive("Park", pose(parkSpot()), bend == null ? null : point(bend), false, null,
                LONG_DRIVE_TIMEOUT).park());
    }

    // Park from the audience half: up the red side (shooter first, no turning), then into PARK.
    private void addParkFromNearSide() {
        steps.add(new Drive("Park: up the side", pose(POINT_3), null, false, null).passThrough().park());
        double[] park = parkSpot();
        if (!parkOnRight()) {
            steps.add(new Drive("Park: up the side", pose(POINT_4), null, false, null).park());
        }
        steps.add(new Drive("Park", pose(new double[]{park[0], park[1], POINT_4[2]}), null, false, null).park());
    }

    protected double timeLeft() {
        return AUTO_SECONDS - autoTimer.seconds();
    }

    // The first intake after the preloads: corner wall intake, or the side flower (2x Flower autos).
    protected void addFirstIntake() {
        if (sideFlowerInsteadOfWall()) {
            addFlowerIntake("side flower", SIDE_FLOWER_APPROACH, SIDE_FLOWER_INTAKE, SIDE_FLOWER_BACK_UP_IN);
        } else {
            addGardenIntake(startAtGarden());
        }
    }

    // fromBeside: coming from beside the garden (GARDEN_START), not from START.
    private void addGardenIntake(boolean fromBeside) {
        if (newThreeTip() && fromBeside) {
            Drive curve = new Drive("Curve to the garden", pose(NEW_GARDEN_LINE_UP), point(NEW_GARDEN_BEND), true, null);
            curve.turnDoneAt = NEW_GARDEN_TURN_DONE;
            steps.add(curve.passThrough());
        } else {
            steps.add(new Drive("Turn toward garden (clear of the wall)", pose(fromBeside ? GARDEN_START_TURN : GARDEN_TURN),
                    null, true, null).passThrough());
            steps.add(new Drive("Drive to garden", pose(fromBeside ? GARDEN_START_APPROACH : GARDEN_APPROACH),
                    null, true, null).passThrough());
        }
        steps.add(new Drive("Up to the balls", pose(GARDEN_SLOW_START), null, true, null).passThrough()
                .speed(fast() ? FAST_GARDEN_APPROACH_SPEED : GARDEN_APPROACH_SPEED));
        for (int i = 1; i <= INTAKE_PASSES; i++) {
            if (i > 1) {
                steps.add(new Drive("Back out " + (i - 1), pose(GARDEN_BACK_OUT), null, true, null, PUSH_TIMEOUT));
            }
            steps.add(new Drive("Sweep into the balls " + i + " (slow)", pose(GARDEN_INTAKE), null, true, null,
                    i == 1 ? FIRST_PUSH_TIMEOUT : SWEEP_TIMEOUT).speed(fast() ? FAST_GARDEN_SWEEP_SPEED : GARDEN_SWEEP_SPEED).endWhenStopped());
        }
        if (GARDEN_EXTRA_PUSH_IN > 0) {
            SlowPush push = new SlowPush("Push farther into the garden", GARDEN_EXTRA_PUSH_IN,
                    GARDEN_EXTRA_PUSH_POWER, GARDEN_EXTRA_PUSH_TIMEOUT);
            if (fast()) {
                push.stall.minSeconds = FAST_PUSH_STALL_MIN;
            }
            steps.add(push);
        }
        steps.add(new Wait("Intake corner (wait)", GARDEN_INTAKE_SECONDS, true));
        steps.add(new KeepIntaking());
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
            steps.add(new FlowerServo("Lower flower intake (while driving)", flowerDownPosition(intake), 0));
            steps.add(new Drive("Drive to " + label, pose(approach), null, false, null));
            steps.add(new ServoSettle("Let flower intake finish tipping", FLOWER_LOWER_SECONDS));
        } else {
            steps.add(new Drive("Drive to " + label, pose(approach), null, false, null));
            steps.add(new FlowerServo("Lower flower intake", flowerDownPosition(intake), FLOWER_LOWER_SECONDS));
        }
        steps.add(new Drive("Intake " + label + " (forward)", pose(intake), null, true, null));
        steps.add(new SlowPush("Slow push into " + label, FLOWER_SLOW_PUSH_IN, FLOWER_SLOW_POWER, FLOWER_SLOW_TIMEOUT));
        steps.add(new Wait("Intake " + label + " (wait)", intakeWait, true));
        addFlowerJiggle(label, intake, h);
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
        Pose bend2 = null; // second bend (null = one)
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

        // Face along the path in the middle of the drive (see NOSE_FIRST). Fast mode only.
        boolean noseFirst = false;

        Drive noseFirst() {
            noseFirst = fast() && NOSE_FIRST;
            return this;
        }

        // Finish turning by this fraction of the path (1 = at the end).
        double turnDoneAt = 1;

        // Hand over to the next step once the robot has driven this far (0 = drive to the end).
        double endAfterIn = 0;

        // End as soon as the robot stops moving (drives into a wall) instead of on the timeout.
        boolean endWhenStopped = false;
        final StallCheck stall = new StallCheck();

        Drive endWhenStopped() {
            endWhenStopped = true;
            return this;
        }

        // Fraction of full speed for this drive (1 = full speed).
        double speed = 1;

        Drive speed(double fraction) {
            speed = fraction;
            return this;
        }

        // Move the flower servo once the robot is this many inches from where this drive started
        // (or when the drive ends, if it ends first).
        double flowerAfterIn = 0;
        double flowerPosition = Double.NaN; // NaN: nothing (left) to move
        Pose startedAt;

        // Going into (or out of) this flower, red side intake point. null = just driving.
        double[] flower = null;
        boolean outOfFlower = false;
        final StuckCheck stuck = new StuckCheck();
        boolean retried = false; // this is already the second try at this drive

        // Stuck: free it from the flower, or back off to the side and carry on from there.
        private void getUnstuck() {
            Pose p = follower.pose();
            double left = p.distance(end);
            double t = follower.following() ? follower.parametricCompletion() : 1;
            double driven = p.distance(startedAt);
            follower.hold(p);
            if (left <= STUCK_CLOSE_ENOUGH_IN) {
                return;
            }
            stuckNote += String.format(" | stuck at %.1f s: %s", autoTimer.seconds(), name);
            if (flower != null) {
                if (outOfFlower) {
                    flowerPosition = Double.NaN; // FreeFlower lifts it once it's out
                }
                addNext(new FreeFlower(flower, outOfFlower, Math.max(1, endAfterIn - driven)));
                return;
            }
            Adjust adjust = new Adjust(Math.atan2(end.y() - p.y(), end.x() - p.x()));
            if (passThrough || retried) {
                addNext(adjust); // on to the next path
                return;
            }
            // The next step needs the robot there, so drive the rest of this path from where it is now.
            // (Same curve, cut off at the part that's already done.)
            Pose b = bend, b2 = bend2;
            if (b2 != null) {
                Pose mid = Pose.interpolate(b, b2, t);
                b2 = Pose.interpolate(b2, end, t);
                b = Pose.interpolate(mid, b2, t);
            } else if (b != null) {
                b = Pose.interpolate(b, end, t);
            }
            Drive again = new Drive(name + " (again)", end, b, runIntake, spinFor, timeout);
            again.bend2 = b2;
            again.retried = true;
            again.isPark = isPark;
            again.speed = speed;
            again.endAfterIn = endAfterIn > 0 ? Math.max(1, endAfterIn - driven) : 0;
            again.flowerAfterIn = Math.max(0, flowerAfterIn - driven);
            again.flowerPosition = flowerPosition;
            flowerPosition = Double.NaN;
            adjust.isPark = isPark;
            addNext(adjust, again);
        }

        Drive flowerServoAfter(double inches, double position) {
            flowerAfterIn = inches;
            flowerPosition = position;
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
            startedAt = start;
            // Turn the short way to the end heading.
            double endHeading = start.heading() + wrap(end.heading() - start.heading());
            Path path = (bend == null) ? line(start, end)
                    : bend2 == null ? curve(start, bend, end) : curve(start, bend, bend2, end);
            path = noseFirst ? path.heading(noseFirstHeading(start.heading(), end.heading()))
                    : path.linear(start.heading(), endHeading, turnDoneAt);
            if (passThrough) {
                path = path.with(Constants.foresightConfig.brakeAtEnd.at(false));
            }
            if (speed < 1) {
                path = path.with(Constants.foresightConfig.maxPathSpeed.at(speed));
            }
            follower.follow(path);
            if (spinFor != null) {
                flywheelTarget = FlywheelSpeedModel.velocityForDistance(end.distance(spinFor));
            }
            timer.reset();
            stall.reset();
            stuck.reset();
        }

        // Along the path, plus what's left of the start angle, plus how much of the end angle is due.
        private Interpolator noseFirstHeading(double from, double to) {
            return (curve, t) -> {
                double along = curve.tangent(t).theta();
                double startOff = wrap(from - curve.tangent(0).theta());
                double endOff = wrap(to - curve.tangent(1).theta());
                double way = curve.pathCompletion(t);
                return along + startOff * (1 - ease(way / NOSE_FIRST_FROM))
                        + endOff * ease((way - NOSE_FIRST_UNTIL) / (1 - NOSE_FIRST_UNTIL));
            };
        }

        // 0 to 1, starting and ending gently.
        private double ease(double x) {
            x = Math.max(0, Math.min(1, x));
            return x * x * (3 - 2 * x);
        }

        @Override
        boolean run() {
            boolean done = drive();
            if (!done && unstick() && !endWhenStopped && stuck.stuck(timer.seconds())) {
                getUnstuck();
                done = true;
            }
            if (!Double.isNaN(flowerPosition)
                    && (done || follower.pose().distance(startedAt) >= flowerAfterIn)) {
                flowerServo.setPosition(flowerPosition);
                servoMoveTimer.reset();
                flowerPosition = Double.NaN;
            }
            return done;
        }

        private boolean drive() {
            if (runIntake) {
                intakePower = INTAKE_POWER;
            }
            if (passThrough) {
                // Next path starts right away, at full speed.
                return follower.atParametricEnd() || timer.seconds() > timeout;
            }
            if (endAfterIn > 0 && follower.pose().distance(startedAt) >= endAfterIn) {
                return true;
            }
            boolean arrived = follower.atParametricEnd() && follower.distanceToEndpoint() < AT_END_INCHES;
            if (endWhenStopped && stall.stalled(timer.seconds())) {
                follower.hold(follower.pose()); // stay against the wall, don't drive back out
                return true;
            }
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

        // Shoot from here instead of where the robot is when this starts (null). It first moves
        // GARDEN_TURN_AFTER_IN straight off the wall, then turns to the cell.
        Pose spot = null;
        Pose startedAt;
        boolean turned = true;

        // Feed for this long instead of the usual time.
        double feedSeconds = -1;

        Shoot feed(double seconds) {
            feedSeconds = seconds;
            return this;
        }

        // Preload wait-for-speed state.
        final ElapsedTime recoverTimer = new ElapsedTime();
        boolean recovering = false;
        boolean recoverArmed = true;
        double heldSeconds = 0;
        // Balls seen leaving: at full power the wheel only slows down when a ball hits it.
        int ballsOut = 0;
        double lastBall = 0, wheelHigh = 0, wheelLow = 0;
        boolean dropping = false;

        // Turn this many degrees counterclockwise past aiming straight at the cell.
        double aimOffsetDeg = 0;

        Shoot aimOffset(double deg) {
            aimOffsetDeg = deg;
            return this;
        }

        // Added to SHOT_VELOCITY for this shot.
        double speedTrim = 0;

        Shoot speedTrim(double tps) {
            speedTrim = tps;
            return this;
        }

        @Override
        void begin() {
            Pose p = follower.pose();
            Pose aimed = aimPose(spot == null ? p : spot, cell);
            aimHeading = wrap(aimed.heading() + Math.toRadians(aimOffsetDeg));
            startedAt = p;
            turned = spot == null;
            follower.hold(turned ? new Pose(aimed.x(), aimed.y(), aimHeading) : spot);
            flywheelTarget = SHOT_VELOCITY + speedTrim;
            keepIntaking = false;
            feeding = false;
            readyTimer.reset();
        }

        @Override
        boolean run() {
            if (!turned && (follower.pose().distance(startedAt) >= GARDEN_TURN_AFTER_IN || readyTimer.seconds() > 0.7)) {
                turned = true;
                follower.hold(new Pose(spot.x(), spot.y(), aimHeading));
            }
            if (!feeding) {
                boolean aimed = Math.abs(Math.toDegrees(wrap(aimHeading - follower.pose().heading()))) <= AIM_TOLERANCE_DEG;
                double error = launcher.getVelocity() - flywheelTarget;
                boolean atSpeed = error >= -FEED_START_BELOW_TPS && error <= LAUNCHER_TOLERANCE;
                boolean spunUp = readyTimer.seconds() > minSpinUp;
                if ((aimed && atSpeed && spunUp) || readyTimer.seconds() > (preload ? PRELOAD_READY_TIMEOUT : SHOOT_READY_TIMEOUT)) {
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
            if (feedSeconds >= 0) {
                feed = feedSeconds;
            }
            double t = feedTimer.seconds();
            if (preload && PRELOAD_WAIT_FOR_SPEED) {
                // Preloads: same as the teleop. After each ball's dip, hold the transfer until the
                // flywheel is back near target (at most RECOVER_MAX_WAIT), then feed the next.
                // Time spent holding is added on, so every ball still gets its full feed time.
                double target = flywheelTarget;
                double actual = launcher.getVelocity();
                boolean nearTarget = actual >= target - BasicTeleopLM1.RECOVER_BELOW_TPS;
                if (recovering) {
                    if (nearTarget || recoverTimer.seconds() > BasicTeleopLM1.RECOVER_MAX_WAIT) {
                        recovering = false;
                        heldSeconds += recoverTimer.seconds();
                        recoverArmed = nearTarget;
                    }
                } else if (nearTarget) {
                    recoverArmed = true;
                } else if (recoverArmed && actual <= target - BasicTeleopLM1.RECOVER_DIP_TPS) {
                    recovering = true;
                    recoverArmed = false;
                    recoverTimer.reset();
                }
                if (recovering) {
                    transferPower = 0;
                }
                if (fast() && preloadsOut(actual, t)) {
                    return true; // all of them are out
                }
                return t > feed + heldSeconds && !recovering;
            }
            double pauseStart = feed * FEED_PAUSE_AT_FRACTION;
            if (FEED_PAUSE_SECONDS > 0 && t >= pauseStart && t < pauseStart + FEED_PAUSE_SECONDS) {
                transferPower = 0; // hold the last ball; flywheel stays at full power (firing)
            }
            return t > feed + Math.max(0, FEED_PAUSE_SECONDS);
        }

        // Counts the preloads as they leave. True once all are out (never true if it misses some:
        // then the full feed time is used).
        private boolean preloadsOut(double actual, double t) {
            if (dropping) {
                wheelLow = Math.min(wheelLow, actual);
                if (actual > wheelLow + PRELOAD_DROP_TPS / 3) {
                    dropping = false;
                    wheelHigh = actual;
                }
            } else {
                wheelHigh = Math.max(wheelHigh, actual);
                if (actual < wheelHigh - PRELOAD_DROP_TPS) {
                    dropping = true;
                    wheelLow = actual;
                    ballsOut++;
                    lastBall = t;
                }
            }
            return ballsOut >= VOLLEY_BALLS && t > lastBall + PRELOAD_LAST_BALL_SECONDS;
        }
    }

    /*
     * A shot done like the LM3 teleop: hold the spot while facing the cell, then AimController turns by
     * the tags (odometry if they aren't seen), the speed comes from the tag distance, and
     * VolleyFeeder feeds. Ends when the balls are out.
     */
    private class TagShoot extends Shoot {
        final Pose spot;
        final ElapsedTime timer = new ElapsedTime();
        double spotInches = SPOT_INCHES;
        double lowerFlower = Double.NaN; // move the flower intake here when it starts shooting
        double heldHeading, aimStart = -1, lockedAt = -1;

        TagShoot(String name, Pose cell, Pose spot) {
            super(name, cell);
            this.spot = spot;
        }

        double speed() {
            return cellSpeed(cell, aimStart >= 0 && tagsShow(cell)
                    ? hive.tagDistance(robot())
                    // Got stuck on the way: it shoots from where it is, not from the spot.
                    : tagDistance(unstick() && aimStart >= 0 && follower.pose().distance(spot) > 2 * SPOT_INCHES
                            ? follower.pose() : spot, cell));
        }

        @Override
        void begin() {
            keepIntaking = false;
            postShotFeeding = false;
            holdSpot();
            timer.reset();
        }

        private void holdSpot() {
            heldHeading = shotHeading(cell);
            follower.hold(new Pose(spot.x(), spot.y(), heldHeading));
        }

        @Override
        boolean run() {
            if (feeder.feeding()) {
                double fed = feeder.seconds(now());
                boolean empty = wheel.hits() >= VOLLEY_BALLS || feeder.sinceHit(now()) > FAST_QUIET_SECONDS;
                if (fed > FAST_MAX_FEED || (fed > FAST_MIN_FEED && empty)) {
                    shotNote = String.format("%d hits, %.0f ticks/s, %s, %.2f s", wheel.hits(), flywheelTarget,
                            tagsShow(cell) ? "tags" : "NO TAGS", timer.seconds());
                    feeder.stop();
                    return true;
                }
                firing = true;
                intakePower = INTAKE_FIRE_POWER;
                return false;
            }

            double error = wrap(shotHeading(cell) - follower.pose().heading());
            double speed = follower.velocity().linSpeed();
            if (aimStart < 0) {
                // Still arriving: the path follower brakes and turns it.
                if (Math.abs(Math.toDegrees(wrap(shotHeading(cell) - heldHeading))) > 1) {
                    holdSpot();
                }
                boolean there = follower.pose().distance(spot) <= spotInches && speed <= SPOT_SPEED;
                if (there || timer.seconds() > SPOT_TIMEOUT) {
                    aimStart = now();
                    aim.start(aimStart);
                }
                return false;
            }
            double window = tagsShow(cell) ? hive.hitWindow(robot()) : Math.toRadians(AimController.LOCK_DEG);
            boolean wasActive = aim.active();
            double turn = aim.update(error, follower.velocity().omega, 0, window, LockOnAim.SETTLE_SECONDS, true, now());
            if (aim.active()) {
                lockedAt = -1;
                follower.manual(0, 0, turn);
            } else {
                if (wasActive || lockedAt < 0) {
                    lockedAt = now();
                    follower.hold(follower.pose()); // stay put, so the shots don't push it around
                }
                if (VolleyFeeder.wheelReady(wheel, flywheelTarget, now() - lockedAt)) {
                    fire();
                }
            }
            boolean lastCall = newThreeTip() && timeLeft() < NEW_LAST_CALL_SECONDS
                    && Math.abs(Math.toDegrees(error)) <= NEW_LAST_CALL_AIM_DEG;
            if (!feeder.feeding() && (lastCall || now() - aimStart > FAST_READY_TIMEOUT)) {
                follower.hold(follower.pose());
                fire();
            }
            return false;
        }

        private void fire() {
            feeder.start((int) Math.round(flywheelTarget), launcher.getVelocity(), now());
            if (!Double.isNaN(lowerFlower)) {
                flowerServo.setPosition(lowerFlower);
                servoMoveTimer.reset();
            }
            firing = true;
            intakePower = INTAKE_FIRE_POWER;
        }
    }

    /*
     * Slow straight push forward (intake first) at a fixed low power, intake on, until the robot
     * has moved `inches` or `timeout` runs out. Then it holds where it stopped.
     */
    // Tells when the robot has stopped moving (pushed up against a wall or a flower).
    private class StallCheck {
        Pose last;
        double lastTime;
        double minSeconds = STALL_MIN_SECONDS;

        void reset() {
            last = follower.pose();
            lastTime = 0;
        }

        boolean stalled(double t) {
            if (t - lastTime < STALL_WINDOW_SECONDS) {
                return false;
            }
            Pose now = follower.pose();
            boolean still = t >= minSeconds && now.distance(last) < STALL_INCHES;
            last = now;
            lastTime = t;
            return still;
        }
    }

    // Like StallCheck, but turning counts as moving, and it looks at the whole last window every loop.
    private class StuckCheck {
        Pose from;
        double since;

        void reset() {
            from = follower.pose();
            since = 0;
        }

        boolean stuck(double t) {
            Pose now = follower.pose();
            if (now.distance(from) >= STUCK_INCHES
                    || Math.abs(Math.toDegrees(wrap(now.heading() - from.heading()))) >= STUCK_DEG) {
                from = now;
                since = t;
            }
            return t >= STUCK_MIN_SECONDS && t - since >= STUCK_WINDOW_SECONDS;
        }
    }

    // Stuck while driving: back off and a little to the side, away from what it ran into.
    private class Adjust extends Step {
        final double travel; // the way it was going (field angle)
        final ElapsedTime timer = new ElapsedTime();
        Pose target;

        Adjust(double travel) {
            super("Stuck: back off and adjust");
            this.travel = travel;
        }

        @Override
        void begin() {
            Pose p = follower.pose();
            double side = travel + Math.PI / 2;
            // To the side that's nearer the middle of our lane (between the side wall and the hive).
            double laneX = alliance() == FieldLM1.Alliance.RED ? 30 : FieldLM1.FIELD_SIZE - 30;
            if (Math.cos(side) * (laneX - p.x()) < 0) {
                side += Math.PI;
            }
            target = new Pose(p.x() - STUCK_BACK_IN * Math.cos(travel) + STUCK_SIDE_IN * Math.cos(side),
                    p.y() - STUCK_BACK_IN * Math.sin(travel) + STUCK_SIDE_IN * Math.sin(side), p.heading());
            follower.hold(target);
            timer.reset();
        }

        @Override
        boolean run() {
            return follower.pose().distance(target) < 1 || timer.seconds() > STUCK_ADJUST_SECONDS;
        }
    }

    // Stuck at a flower: raise the flower intake a bit and wiggle in (or out), then put it back.
    private class FreeFlower extends Step {
        final double[] flower;
        final boolean out;
        final double inches;
        final double heading;
        final ElapsedTime timer = new ElapsedTime();
        Pose startedAt;
        int attempt = 0;

        // out: get out of the flower, `inches` back from here.
        FreeFlower(double[] flower, boolean out, double inches) {
            super("Stuck at the flower: wiggle " + (out ? "out" : "in"));
            this.flower = flower;
            this.out = out;
            this.inches = inches;
            heading = pose(flower).heading();
        }

        @Override
        void begin() {
            startedAt = follower.pose();
            nextTry();
        }

        private void nextTry() {
            attempt++;
            timer.reset();
            flowerServo.setPosition(flowerDownPosition(flower) + attempt * FREE_SERVO_RAISE);
            servoMoveTimer.reset();
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            double t = timer.seconds();
            boolean done = out ? follower.pose().distance(startedAt) >= inches && t > FREE_BACK_SECONDS
                    : flowerShort(flower) <= FREE_SHORT_IN;
            if (done || t > FREE_BACK_SECONDS + FREE_PUSH_SECONDS) {
                if (!done && attempt < FREE_TRIES) {
                    nextTry();
                    return false;
                }
                follower.hold(follower.pose());
                flowerServo.setPosition(out ? BasicTeleopLM1.FLOWER_UP_POSITION : flowerDownPosition(flower));
                servoMoveTimer.reset();
                stuckNote += done ? " (freed)" : " (moved on)";
                return true;
            }
            int side = (int) (t / FREE_WIGGLE_SECONDS) % 2 == 0 ? 1 : -1;
            double goal = heading + side * Math.toRadians(FREE_WIGGLE_DEG);
            double turn = Math.max(-0.4, Math.min(0.4, 3 * wrap(goal - follower.pose().heading())));
            double way = (t < FREE_BACK_SECONDS) == out ? 1 : -1;
            follower.manual(way * FREE_POWER, 0, turn);
            return false;
        }
    }

    // Inches left until the robot is all the way in this flower.
    private double flowerShort(double[] intake) {
        Pose in = pose(intake), p = follower.pose();
        double push = FLOWER_SLOW_PUSH_IN + (intake == SIDE_FLOWER_INTAKE ? SIDE_FLOWER_GRAB_EXTRA_IN : FLOWER_GRAB_EXTRA_IN);
        return push + (in.x() - p.x()) * Math.cos(in.heading()) + (in.y() - p.y()) * Math.sin(in.heading());
    }

    private class SlowPush extends Step {
        double[] flower = null; // the flower it pushes into (red side intake point), if any
        final StallCheck stall = new StallCheck();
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
            stall.reset();
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            follower.manual(power, 0, 0);
            if (follower.pose().distance(startPose) >= inches || timer.seconds() > timeout
                    || stall.stalled(timer.seconds())) {
                follower.hold(follower.pose());
                if (unstick() && flower != null && !(steps.get(stepIndex - 1) instanceof FreeFlower) && flowerShort(flower) > FREE_SHORT_IN
                        && follower.pose().distance(startPose) < inches) {
                    stuckNote += String.format(" | stuck at %.1f s: %s", autoTimer.seconds(), name);
                    addNext(new FreeFlower(flower, false, 0));
                }
                return true;
            }
            return false;
        }
    }

    /*
     * Drive backward (shooter end first) until the robot has reached PUSH_TO_Y, keeping its back
     * square. Fixed power rather than a path, so the partner's weight doesn't matter to Pedro.
     */
    private class PushPartner extends Step {
        final ElapsedTime timer = new ElapsedTime();
        final Pose goal = pose(new double[]{PUSH_LINE_UP[0], PUSH_TO_Y, PUSH_LINE_UP[2]});
        double startY;

        PushPartner() {
            super("Park: push the partner in");
            isPark = true;
        }

        @Override
        void begin() {
            startY = follower.pose().y();
            timer.reset();
        }

        @Override
        boolean run() {
            Pose p = follower.pose();
            boolean there = (p.y() - goal.y()) * Math.signum(goal.y() - startY) >= 0;
            if (there || timer.seconds() > PARTNER_PUSH_TIMEOUT) {
                follower.hold(p);
                return true;
            }
            double turn = Math.max(-0.3, Math.min(0.3, PUSH_HEADING_KP * wrap(goal.heading() - p.heading())));
            follower.manual(-PUSH_POWER, 0, turn);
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
            if (!limelightConnected()) {
                routeNote = String.format("Limelight not connected at %.1f s: no tag check, normal route", autoTimer.seconds());
                addNormalRoute();
                return true;
            }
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
            // Look from the heading the shot will use.
            aimHeading = wrap(aimed.heading() + Math.toRadians(FAR_SHOT_AIM_OFFSET_DEG));
            follower.hold(new Pose(aimed.x(), aimed.y(), aimHeading));
            flywheelTarget = fast() ? cellSpeed(cell, tagDistance(firstFarPose(), cell))
                    : SHOT_VELOCITY + FLOWER_SPOT_SPEED_TRIM;
            if (fast()) {
                follower.hold(firstFarPose());
            }
            looking = false;
            tagStreak = 0;
            stepTimer.reset();
        }

        @Override
        boolean run() {
            if (!limelightConnected()) {
                // Can't check: don't mistake it for "not tipped". Carry on as if the cell is up.
                routeNote = String.format("Limelight not connected at %.1f s: no hive check, shooting", autoTimer.seconds());
                addFarShotRoute(Math.max(0, SHOT_2_MIN_SPIN_UP_SECONDS - stepTimer.seconds()));
                return true;
            }
            if (cameraBlind()) {
                routeNote = String.format("Limelight has seen no tags by %.1f s: no hive check, shooting", autoTimer.seconds());
                addFarShotRoute(Math.max(0, SHOT_2_MIN_SPIN_UP_SECONDS - stepTimer.seconds()));
                return true;
            }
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
            } else if (lookTimer.seconds() > hiveCheckSeconds()) {
                if (goBackToSpot(this, firstFarPose())) {
                    return true;
                }
                routeNote = String.format("no far cell tags at %.1f s: not tipped, crossing the middle", autoTimer.seconds());
                addCrossMiddleRoute();
                return true;
            }
            return false;
        }
    }

    /*
     * 3 tip autos, at the preload spot with the partner's balls: hold aimed at the preload cell and
     * look for its tags. Seen TAG_CONFIRM_LOOPS loops in a row -> up, ready for the 3rd tip. None
     * within HIVE_CHECK_SECONDS of being aimed -> the 2nd tip isn't done, go finish it.
     */
    private class CheckThirdTipReady extends Step {
        final Pose spot = thirdTipSpot();
        final ElapsedTime stepTimer = new ElapsedTime();
        final ElapsedTime lookTimer = new ElapsedTime();
        boolean looking;
        int tagStreak;

        CheckThirdTipReady(String name) {
            super(name);
        }

        @Override
        void begin() {
            follower.hold(spot);
            flywheelTarget = teleopSpeed(tagDistance(spot, cell(SHOT_AUDIENCE_CELL)));
            looking = false;
            tagStreak = 0;
            stepTimer.reset();
        }

        @Override
        boolean run() {
            if (!limelightConnected()) {
                routeNote += String.format(" | no Limelight at %.1f s: shooting the 3rd tip", autoTimer.seconds());
                addThirdTipRoute();
                return true;
            }
            if (cameraBlind()) {
                routeNote += String.format(" | no tags seen by %.1f s: shooting the 3rd tip", autoTimer.seconds());
                addThirdTipRoute();
                return true;
            }
            tagStreak = preloadCellTagVisible() ? tagStreak + 1 : 0;
            if (tagStreak >= FarWallTagAutoLM1.TAG_CONFIRM_LOOPS) {
                routeNote += String.format(" | 3rd tip ready at %.1f s", autoTimer.seconds());
                addThirdTipRoute();
                return true;
            }
            if (!looking) {
                boolean aimed = Math.abs(Math.toDegrees(wrap(spot.heading() - follower.pose().heading()))) <= AIM_TOLERANCE_DEG;
                if (aimed || stepTimer.seconds() > HIVE_AIM_TIMEOUT) {
                    looking = true;
                    lookTimer.reset();
                }
            } else if (lookTimer.seconds() > hiveCheckSeconds()) {
                if (goBackToSpot(this, spot)) {
                    return true;
                }
                routeNote += String.format(" | 3rd tip not ready at %.1f s: finishing the 2nd", autoTimer.seconds());
                addFinishSecondTipRoute();
                return true;
            }
            return false;
        }
    }

    // Hold position until the robot has turned to `heading` (or the timeout runs out).
    // Turn in place to a heading (holding the spot it's at), intake on. Ends when there or on timeout.
    private class Twist extends Step {
        final double heading;
        final ElapsedTime timer = new ElapsedTime();

        Twist(String name, double heading) {
            super(name);
            this.heading = heading;
        }

        @Override
        void begin() {
            Pose p = follower.pose();
            follower.hold(new Pose(p.x(), p.y(), heading));
            timer.reset();
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            boolean turned = Math.abs(Math.toDegrees(wrap(heading - follower.pose().heading()))) <= 1.5;
            return turned || timer.seconds() > FLOWER_JIGGLE_TIMEOUT;
        }
    }

    // Pushed into the flower, intake on: twist left, right, left... until the time is up, with the
    // flower intake servo going a little up and down.
    private class Jiggle extends Step {
        final double straight, seconds;
        final ElapsedTime timer = new ElapsedTime();
        final ElapsedTime twistTimer = new ElapsedTime();
        Pose spot;
        int side;

        Jiggle(String name, double straight, double seconds) {
            super(name);
            this.straight = straight;
            this.seconds = seconds;
        }

        @Override
        void begin() {
            spot = follower.pose();
            timer.reset();
            twist(1);
        }

        private void twist(int newSide) {
            side = newSide;
            twistTimer.reset();
            follower.hold(new Pose(spot.x(), spot.y(), target()));
        }

        private double target() {
            return wrap(straight + side * Math.toRadians(FLOWER_JIGGLE_DEG));
        }

        @Override
        boolean run() {
            intakePower = INTAKE_POWER;
            boolean turned = Math.abs(Math.toDegrees(wrap(target() - follower.pose().heading()))) <= 1.5;
            if (turned || twistTimer.seconds() > FLOWER_JIGGLE_TIMEOUT) {
                twist(-side);
            }
            boolean done = timer.seconds() > seconds;
            boolean up = !done && (int) (timer.seconds() / FLOWER_SERVO_JIGGLE_SECONDS) % 2 == 1;
            flowerServo.setPosition(FLOWER_SERVO_JIGGLE[up ? 1 : 0]);
            return done;
        }
    }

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
    // False if it's missing or hasn't answered for 0.25 s.
    private boolean limelightConnected() {
        return limelight != null && limelight.isConnected();
    }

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
