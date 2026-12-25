package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.teamcode.Java.Shooter.BallCounter;
import org.firstinspires.ftc.teamcode.Java.Shooter.FlywheelSpeedModel;
import org.firstinspires.ftc.teamcode.Java.Shooter.JamGuard;
import org.firstinspires.ftc.teamcode.Java.Shooter.VolleyFeeder;
import org.firstinspires.ftc.teamcode.Java.Shooter.VolleyPacer;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * NEW RAPID FIRE teleop (RedNewRapidFire / BlueNewRapidFire). Everything TeleopLM3 does, plus:
 *
 *   PACED RAPID FIRE     never stops between balls, and learns the fastest transfer speed that keeps
 *                        them all landing in the same place (VolleyPacer)
 *   STOPS ITSELF         the one-tap shot ends as soon as 4 balls are seen leaving
 *   SHOOT WHEN READY     gamepad 2 LEFT TRIGGER: keeps aiming while driving, and shoots by itself as soon as
 *                        the aim, the wheel and the driving speed are all good
 *   MOVING SHOTS         the aim and the wheel speed allow for the robot's own movement
 *   SPINS UP AHEAD       while driving, the wheel gets ready for where the robot is about to be
 *   TURN FIRST           while tracking, aiming gets its motor power before driving does
 *   PUSHED               shoved by another robot after A: it lifts the brakes, keeps turning to the hive, holds
 *                        the balls while the aim is off, and shoots the rest once it's back on
 *   JAM CLEARING         a stuck intake backs up for a moment (JamGuard)
 *   FASTER LOOPS         all encoders in one read per hub, no slow readings while shooting
 *   SHOT LOG             every volley goes in a file (ShotLog)
 *
 * EXTRA CONTROLS (the rest is the same as TeleopLM3)
 *   gamepad 2  LEFT TRIGGER (hold)    shoot when ready. Let go and pull again for the next volley.
 *   Removed: gamepad 1 RIGHT BUMPER and BACK, and gamepad 2 Y. The wheel speed is always automatic.
 *   The top line on the Driver Station is the ball count.
 *   Gamepad 1 rumbles when the robot is probably full (4 balls counted going in).
 */
@Config
public abstract class NewRapidFireTeleop extends TeleopLM3 {

    // The one-tap shot ends this long after the 4th ball hits the wheel (seconds).
    public static double DONE_AFTER_SECONDS = 0.12;
    // Fewer than 4 seen: it feeds at least MIN_FEED, then until no ball has hit for QUIET.
    public static double MIN_FEED_SECONDS = 0.9, QUIET_SECONDS = 0.4;

    // Shoot when ready: drive slower than this (in/s), and turn within this of what the aim needs (deg/s).
    public static double SHOOT_MAX_SPEED = 15, SHOOT_MAX_TURN = 45;
    // ...with the aim inside this share of the window that scores, for this long (seconds).
    public static double SHOOT_WINDOW = 0.8, SHOOT_SETTLE_SECONDS = 0.06;

    // Aim off by this much more than the window that scores: no balls go in until it's back (degrees).
    public static double HOLD_FIRE_EXTRA_DEG = 0.5;
    // Off for this long in the middle of a volley: start again, with the speed for the new distance (seconds).
    public static double RESTART_SECONDS = 0.15;

    // PUSHED (after A). Sliding faster than this with the sticks let go counts as being pushed (in/s).
    public static double PUSHED_SPEED = 5;
    // ...or knocked off target, for this long (seconds).
    public static double PUSHED_AFTER_SECONDS = 0.08;
    // The robot may still be rolling this long after the driver lets go of the sticks (seconds).
    public static double ROLL_SECONDS = 0.5;
    // Gives up after being pushed around this long (seconds).
    public static double PUSHED_MAX_SECONDS = 4;

    // false = ignore the robot's movement when aiming and picking the speed.
    public static boolean LEAD_MOVEMENT = true;
    // Slower than LEAD_FROM (in/s) counts as standing still. Full effect from LEAD_FULL.
    public static double LEAD_FROM = 2, LEAD_FULL = 5;
    // While just driving, get the wheel ready for where the robot will be this far ahead (seconds).
    public static double SPIN_AHEAD_SECONDS = 0.35;

    private static final double VELOCITY_WINDOW_SECONDS = 0.08;
    private static final double MAX_DRIVE_SPEED = 80; // in/s: faster is a bad odometry reading

    final VolleyPacer pacer = new VolleyPacer();
    private final JamGuard jams = new JamGuard();
    private final ShotLog log = new ShotLog();
    private final List<LynxModule> hubs = new ArrayList<>();

    private boolean wasFeeding = false;
    private boolean shootNow = false, shotDone = false;   // shoot when ready
    private double readySince = Double.NaN;
    private String waitingFor = "hold gamepad 2 left trigger";

    private boolean wasFull = false;

    private boolean pushed = false; // pushed during A: it tracks the hive and shoots when ready
    private double pushedTime, shovedSince = Double.NaN, lastStick = -10;
    private double offAimSince = Double.NaN, lastOffAim = -10;
    private boolean interrupted = false; // balls were held back during this volley
    private int shotBefore = 0;          // balls that left before the volley was started again

    private double lastLoop = Double.NaN, loopMs = 0;

    @Override
    public void init() {
        super.init();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hubs.add(hub);
        }
    }

    private void newReadings() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache(); // without this every encoder would keep its old value
        }
    }

    @Override
    public void init_loop() {
        newReadings();
        super.init_loop();
    }

    @Override
    public void start() {
        newReadings();
        super.start();
    }

    @Override
    public void loop() {
        newReadings();
        double time = now();
        if (!Double.isNaN(lastLoop)) {
            loopMs += 0.05 * ((time - lastLoop) * 1000 - loopMs);
        }
        lastLoop = time;
        graphs.skipReadings = feeder.feeding();
        super.loop();
    }

    @Override
    public void stop() {
        super.stop();
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.OFF); // back to normal for the next OpMode
        }
        log.close();
    }

    // ---------- Movement ----------

    // Driving speed {x, y} in in/s, odometry directions. 0 when nearly still, never more than max.
    private double[] velocity(double max) {
        double[] r = robot(), before = rawPoseAt(now() - VELOCITY_WINDOW_SECONDS);
        double vx = (r[0] - before[0]) / VELOCITY_WINDOW_SECONDS, vy = (r[1] - before[1]) / VELOCITY_WINDOW_SECONDS;
        double share = (Math.hypot(vx, vy) - LEAD_FROM) / (LEAD_FULL - LEAD_FROM);
        share = LEAD_MOVEMENT ? Math.max(0, Math.min(1, share)) : 0;
        share *= Math.min(1, max / Math.max(1, Math.hypot(vx, vy)));
        return new double[]{vx * share, vy * share};
    }

    /*
     * A ball keeps the robot's speed while it flies. That's the same as shooting standing still from
     * where the robot would be when the ball lands, so aim and speed are worked out for that spot.
     * direction = odometry direction to the hive. Returns {turn needed (radians), new distance}.
     */
    static double[] lead(double direction, double distance, double vx, double vy, double seconds) {
        double dx = distance * Math.cos(direction) - vx * seconds;
        double dy = distance * Math.sin(direction) - vy * seconds;
        return new double[]{wrap(Math.atan2(dy, dx) - direction), Math.hypot(dx, dy)};
    }

    // For a ball shot now. It never shoots faster than SHOOT_MAX_SPEED, so it doesn't lead for more.
    private double[] shotLead(double direction, double distance) {
        double[] v = velocity(SHOOT_MAX_SPEED);
        return lead(direction, distance, v[0], v[1], FlywheelSpeedModel.flightSeconds(distance));
    }

    @Override
    protected double aimError(Pose pose) {
        double error = super.aimError(pose);
        if (aim.state() != AimController.State.TRACKING) {
            return error; // A stops the robot first
        }
        // Direction to the hive, back from the error (see TeleopLM3.aimError).
        double direction = error + robot()[2] - Math.PI - Math.toRadians(AIM_OFFSET_DEG);
        double distance = Math.hypot(activeCell.x() - pose.x(), activeCell.y() - pose.y());
        return wrap(error + shotLead(direction, distance)[0]);
    }

    @Override
    protected double speedDistance(Pose current) {
        double distance = super.speedDistance(current);
        Pose cell = chooseCell(current);
        double direction = Math.atan2(cell.y() - current.y(), cell.x() - current.x()) - fieldTurn();
        if (atShotSpeed) {
            return shotLead(direction, distance)[1];
        }
        double[] v = velocity(MAX_DRIVE_SPEED);
        return Math.max(CRUISE_MIN_IN, lead(direction, distance, v[0], v[1], SPIN_AHEAD_SECONDS)[1]);
    }

    // While tracking, the turn gets its power first and driving gets what's left.
    @Override
    void mecanumDrive(double forward, double strafe, double rotate) {
        double drive = Math.abs(forward) + Math.abs(strafe), room = 1 - Math.min(1, Math.abs(rotate));
        if (aim.state() == AimController.State.TRACKING && drive > room) {
            forward *= room / drive;
            strafe *= room / drive;
        }
        super.mecanumDrive(forward, strafe, rotate);
    }

    @Override
    boolean hasBackAndY() {
        return false;
    }

    // ---------- Pushed ----------

    @Override
    protected void onAimTap() {
        if (!pushed) {
            super.onAimTap();
        }
    }

    @Override
    protected double turnCommand(double forward, double strafe, double driverTurn) {
        updatePushed(forward != 0 || strafe != 0, Math.abs(driverTurn) > STICK_CANCEL);
        return super.turnCommand(forward, strafe, driverTurn);
    }

    private void updatePushed(boolean driving, boolean turning) {
        double time = now();
        if (driving || turning) {
            lastStick = time;
        }
        if (pushed) {
            boolean tooLong = time - pushedTime > PUSHED_MAX_SECONDS;
            if (tooLong && !shotDone) {
                gamepad2.rumbleBlips(2);
            }
            // The left stick still drives, to push back or get away.
            pushed = !tooLong && !shotDone && !turning && !gamepad2.b;
            return;
        }
        boolean sliding = driveSpeed() > PUSHED_SPEED && time - lastStick > ROLL_SECONDS;
        boolean knocked = aim.locked() && offAim();
        // About to give up on lining up, and still off.
        boolean cantTurn = aim.state() == AimController.State.TURNING && offAim()
                && time - tapTime > LockOnAim.TIMEOUT_SECONDS - 0.15;
        if (!(autoShot || autoFiring) || shootHeld() || !(sliding || knocked || cantTurn)) {
            shovedSince = Double.NaN;
        } else if (Double.isNaN(shovedSince)) {
            shovedSince = time;
        } else if (time - shovedSince >= PUSHED_AFTER_SECONDS) {
            shovedSince = Double.NaN;
            pushed = true;
            pushedTime = time;
            tappedWhileTracking = false;
            shotDone = false;
            shootNow = feeder.feeding(); // carry on with the volley
            readySince = Double.NaN;
        }
    }

    private boolean offAim() {
        return (aim.active() || aim.locked())
                && Math.abs(headingErrorRad) > hitWindow() + Math.toRadians(HOLD_FIRE_EXTRA_DEG);
    }

    // The brakes would stop it from turning back to the hive.
    @Override
    protected boolean brakesDown(boolean moving, boolean trigger) {
        if (pushed) {
            brakesOn = brakesWereAligned = false;
            return false;
        }
        return super.brakesDown(moving, trigger);
    }

    // ---------- Shoot when ready ----------

    private boolean shootHeld() {
        return gamepad2.left_trigger > FIRE_TRIGGER_THRESHOLD;
    }

    @Override
    boolean trackHeld() {
        return shootHeld() || pushed; // not the right bumper
    }

    @Override
    boolean fireNow(double time) {
        if (!trackHeld()) {
            shootNow = shotDone = false;
            shotBefore = 0;
            readySince = Double.NaN;
            waitingFor = "hold gamepad 2 left trigger";
            return false;
        }
        if (gamepad2.b) {
            shootNow = false;
            shotDone = true; // stopped until the trigger is let go
        }
        if (shootNow && feeder.feeding() && volleyOver(time)) {
            shootNow = false;
            shotDone = true;
        }
        if (shootNow && feeder.feeding() && time - offAimSince > RESTART_SECONDS) {
            shootNow = false; // wait until it's ready again
            shotBefore += pacer.count();
            shotDone = shotBefore >= 4;
        }
        if (shootNow || shotDone) {
            waitingFor = shootNow ? "SHOOTING" : "done, let go to shoot again";
            return shootNow;
        }
        waitingFor = notReady();
        if (!waitingFor.isEmpty()) {
            readySince = Double.NaN;
        } else if (Double.isNaN(readySince)) {
            readySince = time;
        }
        shootNow = waitingFor.isEmpty() && time - readySince >= SHOOT_SETTLE_SECONDS;
        return shootNow;
    }

    // What's still wrong, or "" when a ball fed now should score.
    private String notReady() {
        if (aim.state() != AimController.State.TRACKING) {
            return "not aiming (let go of the right stick)";
        }
        if (autoSpeed && !atShotSpeed) {
            return "hive not seen yet";
        }
        if (driveSpeed() > SHOOT_MAX_SPEED) {
            return "drive slower";
        }
        if (Math.abs(headingErrorRad) > SHOOT_WINDOW * hitWindow()
                || Math.abs(turnRate() - directionRate()) > Math.toRadians(SHOOT_MAX_TURN)) {
            return "turning to the hive";
        }
        return VolleyFeeder.wheelReady(wheel, cappedTarget(), 0) ? "" : "flywheel speed";
    }

    // ---------- Shooting ----------

    @Override
    protected int flywheelTarget() {
        int target = super.flywheelTarget();
        // While feeding it's frozen, with the boost already in it.
        return feeder.feeding() || target <= 0 ? target : target + (int) Math.round(pacer.boost());
    }

    @Override
    double feedPower() {
        // Off the hive, or just shoved: hold the balls. Gamepad 2's right trigger fires no matter what.
        boolean shoved = aim.locked() && driveSpeed() > PUSHED_SPEED;
        if (feeder.feeding() && (offAim() || shoved) && gamepad2.right_trigger <= FIRE_TRIGGER_THRESHOLD) {
            lastOffAim = now();
            if (Double.isNaN(offAimSince)) {
                offAimSince = lastOffAim;
            }
            interrupted = true;
            return 0;
        }
        offAimSince = Double.NaN;
        return feeder.feeding() ? TRANSFER_FEED_POWER * pacer.power(feeder.target(), wheel.speed()) : 0;
    }

    @Override
    boolean pushNow() {
        return feeder.feeding();
    }

    @Override
    boolean volleyOver(double time) {
        double fed = feeder.seconds(time);
        if (shotBefore + pacer.count() >= 4) {
            return pacer.count() == 0 || time - pacer.lastBallTime() > DONE_AFTER_SECONDS;
        }
        if (time - lastOffAim < QUIET_SECONDS) {
            return false; // balls were just held back, so no hits doesn't mean it's empty
        }
        return fed > AUTO_MAX_SECONDS || (fed > MIN_FEED_SECONDS && feeder.sinceHit(time) > QUIET_SECONDS);
    }

    @Override
    void launch() {
        double time = now();
        super.launch();
        boolean feeding = feeder.feeding();
        if (feeding && !wasFeeding) {
            interrupted = false;
            offAimSince = Double.NaN;
            pacer.start(feeder.target() - pacer.boost(), actual, wheel.topSpeed());
        } else if (feeding) {
            pacer.update(actual, time);
        } else if (wasFeeding) {
            double pace = pacer.pace(), boost = pacer.boost();
            boolean allSeen = shotBefore + pacer.count() >= 4;
            if (interrupted) {
                pacer.finishWithoutLearning();
            } else {
                pacer.finish((wheel.speedAfterFullPower(0.1) - wheel.speed()) / 0.1);
            }
            if (allSeen) {
                ballCounter.setEmpty();
            }
            log.add(String.format(Locale.US, "%s,%s,%.1f,%d,%.2f,%.2f,%.0f,%s",
                    new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()),
                    getClass().getSimpleName(), speedDistance(currentPose()), feeder.target(),
                    launcherVoltage.voltage(), pace, boost, pacer.lastVolley()));
        }
        wasFeeding = feeding;

        boolean intaking = gamepad2.a && !gamepad2.b && !firing;
        if (intaking) {
            intakePower = jams.power(true, INTAKE_POWER, ballCounter.amps(), time);
        } else {
            jams.power(false, 0, 0, time);
        }
        boolean full = ballCounter.balls() >= 4;
        if (full && !wasFull) {
            gamepad1.rumble(200);
        }
        wasFull = full;
    }

    // ---------- Telemetry ----------

    // Top line on the Driver Station, like: BALLS  [O O O -]  3 of 4
    @Override
    void showBalls() {
        StringBuilder row = new StringBuilder("[");
        for (int i = 0; i < BallCounter.MAX_BALLS; i++) {
            row.append(i < ballCounter.balls() ? " O" : " -");
        }
        telemetry.addData("BALLS", BallCounter.ENABLED ? row + " ]  " + ballCounter.status() : "counter off");
        telemetry.addLine();
    }

    @Override
    protected void extraTelemetry() {
        super.extraTelemetry();
        telemetry.addData("Shoot when ready", (pushed ? "PUSHED, " : "") + waitingFor);
        telemetry.addData("Pace", "transfer %.2f, boost %+.0f", pacer.pace(), pacer.boost());
        telemetry.addData("Last balls off by", pacer.lastVolley());
        telemetry.addData("Intake", jams.status());
        telemetry.addData("Loop", "%.0f ms", loopMs);
    }

    @Override
    protected void addGraphs(TelemetryPacket packet) {
        super.addGraphs(packet);
        packet.put("Pace (transfer power)", pacer.pace());
        packet.put("Pace boost", pacer.boost());
        packet.put("Pace balls seen", pacer.count());
    }
}
