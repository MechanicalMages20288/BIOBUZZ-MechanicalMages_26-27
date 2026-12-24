package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;
import org.firstinspires.ftc.teamcode.Java.Shooter.FlywheelBrain;
import org.firstinspires.ftc.teamcode.Java.Shooter.VolleyFeeder;

import java.util.List;

/*
 * The LM3 teleops (RedTeleopLM3 / BlueTeleopLM3).
 * The thinking is in classes with no hardware in them (so they can be simulated):
 *   HiveTracker    where the hive opening is, from the tags, remembered while they're hidden
 *   AimBrain       turning to it, tracking it while driving, re-aiming after a bump
 *   FlywheelBrain  the flywheel motor power, and noticing each ball
 *   VolleyFeeder   when to push each ball in
 * This class connects them to the robot and decides when to feed.
 *
 * GAMEPAD 1
 *   A (tap)              DOES EVERYTHING: aims, spins up, brakes, shoots every ball, lifts the brakes.
 *                        Moving a stick stops it once it's shooting (the right stick any time), and so
 *                        does gamepad 2 B. It doesn't shoot if it can't lock on or never sees tags.
 *   RIGHT BUMPER (hold)  keep the shooter facing the hive while driving with the left stick
 * GAMEPAD 2
 *   RIGHT TRIGGER (hold) fire by hand (backup). It can be held early: it waits for the aim and the wheel, then feeds.
 *   One long rumble = locked and at speed. Two short ones = the lock-on ran out of time.
 *
 * FLYWHEEL SPEED: idles at IDLE_TPS. After A (or while RIGHT BUMPER is held), once tags are seen, it
 * goes to the speed for this distance and stays until the driver drives away. The speed is frozen
 * for a whole volley, so all balls get the same shot.
 *
 * If something is missing it falls back: no tags -> remembered hive spot -> odometry; no flywheel
 * encoder -> plain power; waiting for aim or speed always has a time limit.
 */
@Config
public abstract class TeleopLM3 extends LimelightTagAimTeleop {

    // Flywheel speed (ticks/s) whenever it isn't at a shot's target speed.
    public static int IDLE_TPS = 1400;

    // Aim with the remembered hive spot for this long after the tags were last seen (seconds).
    public static double REMEMBER_SECONDS = 4;
    // Pictures taken while turning faster than this are blurry: skipped.
    public static double MAX_BLUR_DEG_S = 150;

    // Longest the trigger waits for the aim (seconds). After that it feeds anyway.
    public static double AIM_MAX_WAIT = 1.5;
    // One-tap shot (A). false = A only aims, and the trigger fires.
    public static boolean AUTO_SHOOT = true;
    // It feeds for at least AUTO_MIN, then stops once no ball has hit the wheel for AUTO_QUIET, and
    // never feeds longer than AUTO_MAX (seconds).
    public static double AUTO_MIN_SECONDS = 1.5, AUTO_QUIET_SECONDS = 0.5, AUTO_MAX_SECONDS = 3;
    // The robot must be driving slower than this before it starts (in/s).
    public static double AUTO_MAX_DRIVE_SPEED = 5;

    private static final double SPEED_WINDOW_SECONDS = 0.06; // driving speed is measured over this

    private final FlywheelBrain wheel = new FlywheelBrain();
    private final AimBrain aim = new AimBrain();
    private HiveTracker hive = new HiveTracker();
    private HiveCamera camera;

    private boolean aimTapped = false;    // A was tapped and the driver hasn't driven away since
    private boolean atShotSpeed = false;  // ...and the tags were seen
    private boolean tappedWhileTracking = false;
    private double tapTime = -10;
    private boolean wasTimedOut = false;
    private boolean brakesOn = false, brakesFired = false, brakesWereAligned = false;

    private boolean autoShot = false;     // A was tapped: shoot as soon as it's locked
    private boolean autoFiring = false;   // ...and now it's shooting

    // This volley.
    private boolean triggerWasHeld = false;
    private final VolleyFeeder feeder = new VolleyFeeder();
    private double triggerTime, aimedTime;
    private String lastVolley = "none yet";

    @Override
    public void init() {
        super.init();
        camera = new HiveCamera(hardwareMap.get(Limelight3A.class, LimelightPositionLM1.LIMELIGHT_NAME),
                alliance() == FieldLM1.Alliance.RED);
        // FlywheelBrain decides the motor power itself. The encoder still reads speed.
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void start() {
        super.start();
        hive = new HiveTracker(); // the Pinpoint may have reset its position during INIT
    }

    // ---------- Where the hive is ----------

    private double[] robot() {
        return rawPoseAt(now());
    }

    private boolean hiveKnown() {
        return hive.usable(now(), REMEMBER_SECONDS);
    }

    private void readTags() {
        List<HiveTracker.Tag> tags = camera.newTags();
        if (!tags.isEmpty() && Math.abs(Math.toDegrees(turnRate())) <= MAX_BLUR_DEG_S) {
            double taken = now() - camera.age();
            hive.addFrame(tags, rawPoseAt(taken), fieldTurn(), taken);
        }
    }

    @Override
    protected void updatePose() {
        super.updatePose();
        readTags();

        boolean tracking = gamepad1.right_bumper;
        boolean driving = Math.abs(gamepad1.left_stick_x) > STICK_CANCEL
                || Math.abs(gamepad1.left_stick_y) > STICK_CANCEL
                || Math.abs(gamepad1.right_stick_x) > STICK_CANCEL;
        if (driving && !aiming && !tracking && !feeder.feeding()) {
            aimTapped = false;
            atShotSpeed = false;
        }
        if ((aimTapped || tracking) && !atShotSpeed && !feeder.feeding() && hive.usable(now(), AIM_MAX_AGE_SECONDS)) {
            atShotSpeed = true;
            launcherAtSpeed = false; // that was for IDLE_TPS; launch() checks the new speed this loop
        }
    }

    // ---------- Aim ----------

    @Override
    protected void onAimTap() {
        if (autoFiring) {
            return; // a second tap doesn't interrupt the shot
        }
        autoShot = AUTO_SHOOT;
        tappedWhileTracking = gamepad1.right_bumper; // A wins until the bumper is let go
        aimTapped = true;
        aiming = true;
        aligned = false;
        tapTime = now();
        aim.start(tapTime);
    }

    @Override
    protected double aimError(Pose pose) {
        if (!hiveKnown()) {
            return super.aimError(pose); // the tags if they were just seen, or else odometry
        }
        double[] r = robot();
        return wrap(hive.direction(r) + Math.PI + Math.toRadians(AIM_OFFSET_DEG) - r[2]);
    }

    private double hitWindow() {
        return hiveKnown() ? hive.hitWindow(robot()) : Math.toRadians(AimBrain.LOCK_DEG);
    }

    // How fast the hive's direction is changing because the robot is driving (rad/s).
    private double directionRate() {
        if (!hiveKnown()) {
            return 0;
        }
        double[] r = robot(), before = rawPoseAt(now() - SPEED_WINDOW_SECONDS);
        return hive.directionRate(r, (r[0] - before[0]) / SPEED_WINDOW_SECONDS,
                (r[1] - before[1]) / SPEED_WINDOW_SECONDS);
    }

    @Override
    protected double turnCommand(double forward, double strafe, double driverTurn) {
        double time = now();
        Pose pose = currentPose();
        activeCell = chooseCell(pose);
        headingErrorRad = aimError(pose);

        boolean turning = Math.abs(driverTurn) > STICK_CANCEL;
        boolean moving = forward != 0 || strafe != 0 || turning || gamepad2.left_bumper || gamepad2.right_bumper;
        if (!gamepad1.right_bumper) {
            tappedWhileTracking = false;
        }
        if (gamepad1.right_bumper && !turning && !tappedWhileTracking) {
            aim.track(time);
        } else if (aim.state() == AimBrain.State.TRACKING) {
            aim.cancel();
        } else if (aim.active() && turning && time - tapTime > CANCEL_GRACE_SECONDS) {
            aim.cancel();
        } else if (aim.locked() && moving) {
            aim.cancel(); // the driver took over: stop watching
        }

        boolean canReaim = !feeder.feeding() && !autoFiring && gamepad2.right_trigger <= FIRE_TRIGGER_THRESHOLD;
        double settle = hiveKnown() ? LockOnAim.SETTLE_SECONDS : settleSeconds();
        double turn = aim.update(headingErrorRad, turnRate(), directionRate(), hitWindow(), settle, canReaim, time);
        aiming = aim.active();
        aligned = aim.locked();

        boolean timedOut = aim.state() == AimBrain.State.TIMED_OUT;
        if (timedOut && !wasTimedOut) {
            gamepad2.rumbleBlips(2);
        }
        wasTimedOut = timedOut;
        updateAutoShot(moving);
        if (aiming) {
            return -turn; // a positive turn command is clockwise
        }
        return Math.abs(driverTurn) < TURN_DEADBAND ? 0 : driverTurn;
    }

    // Starts the shot once A has locked on, and drops it if the driver takes over or the lock failed.
    private void updateAutoShot(boolean moving) {
        boolean lost = !aim.locked() && aim.state() != AimBrain.State.TURNING;
        if (lost || gamepad2.b || (autoFiring && moving)) {
            autoShot = false;
            autoFiring = false;
        }
        // The speed is only right once tags were seen (or it's the driver's manual speed).
        boolean speedKnown = atShotSpeed || !autoSpeed;
        if (autoShot && aim.locked() && speedKnown && driveSpeed() < AUTO_MAX_DRIVE_SPEED) {
            autoShot = false;
            autoFiring = true;
        }
    }

    private double driveSpeed() {
        double[] r = robot(), before = rawPoseAt(now() - SPEED_WINDOW_SECONDS);
        return Math.hypot(r[0] - before[0], r[1] - before[1]) / SPEED_WINDOW_SECONDS;
    }

    // Down from the lock until the shooting is over, however long the volley takes. Up to move or re-aim.
    @Override
    protected boolean brakesDown(boolean moving, boolean trigger) {
        trigger |= autoFiring;
        if (aligned && !brakesWereAligned) {
            brakesOn = true;
            brakesFired = false;
        }
        brakesWereAligned = aligned;
        if (brakesOn && trigger) {
            brakesFired = true;
        }
        if (brakesOn && brakesFired && !trigger) {
            brakesOn = false;
            aim.cancel(); // volley done: stop watching too
        }
        if (moving || !aligned) {
            brakesOn = false;
        }
        return brakesOn;
    }

    // ---------- Flywheel speed ----------

    @Override
    protected boolean idling() {
        return autoSpeed && !atShotSpeed;
    }

    @Override
    protected int idleSpeed() {
        return IDLE_TPS;
    }

    @Override
    protected String idleReason() {
        return aimTapped ? "A TAPPED, NO TAGS YET" : "IDLE (tap A)";
    }

    @Override
    protected double speedDistance(Pose current) {
        return atShotSpeed && hive.everSeen() ? hive.tagDistance(robot()) : super.speedDistance(current);
    }

    @Override
    protected int flywheelTarget() {
        return feeder.feeding() ? feeder.target() : super.flywheelTarget();
    }

    // ---------- Shooting ----------

    @Override
    void launch() {
        double time = now();
        if (autoFiring && feeder.feeding()) {
            double fed = feeder.seconds(time);
            if (fed > AUTO_MAX_SECONDS || (fed > AUTO_MIN_SECONDS && feeder.sinceHit(time) > AUTO_QUIET_SECONDS)) {
                autoFiring = false; // empty
            }
        }
        firing = autoFiring || gamepad2.right_trigger > FIRE_TRIGGER_THRESHOLD;
        actual = launcher.getVelocity();
        launcherVoltage.update();

        if (firing && !triggerWasHeld) {
            triggerTime = time;
            aimedTime = Double.NaN;
        }
        if (!firing && feeder.feeding()) {
            lastVolley = String.format("%d ball hits seen, lowest %.0f under target, %.2f s",
                    wheel.hits(), feeder.biggestDrop(), feeder.seconds(time));
            feeder.stop();
        }
        triggerWasHeld = firing;

        int target = cappedTarget();
        commanded = target;
        // Never brakes the wheel once balls are on their way.
        double power = wheel.update(time, target, actual, launcherVoltage.voltage(),
                feeder.feeding(), !feeder.feeding());
        if (actual > LAUNCHER_MAX_VELOCITY) {
            power = Math.min(0, power); // hard cap: over 4000 RPM, no power
        }
        launcher.setPower(power);

        double error = actual - target;
        launcherAtSpeed = error >= -READY_UNDER_TPS && error <= READY_OVER_TPS;

        if (firing && !feeder.feeding() && readyToFeed(time, target)) {
            feeder.start(target, actual, time);
        }
        feeder.update(wheel, actual, time);

        if (firing) {
            transferPower = feeder.push() ? TRANSFER_FEED_POWER : 0;
            intakePower = INTAKE_FIRE_POWER;
        } else if (gamepad2.b) {
            transferPower = TRANSFER_OUTTAKE_POWER;
        } else if (gamepad2.a) {
            transferPower = TRANSFER_INTAKE_POWER;
        } else {
            transferPower = TRANSFER_HOLD_POWER;
        }
        transfer.setPower(transferPower);
    }

    // The trigger is held: is it time for the first ball?
    private boolean readyToFeed(double time, int target) {
        if (Double.isNaN(aimedTime)) {
            boolean stillAiming = aim.state() == AimBrain.State.TURNING
                    || (aim.state() == AimBrain.State.TRACKING && Math.abs(headingErrorRad) > hitWindow());
            if (stillAiming && time - triggerTime < AIM_MAX_WAIT) {
                return false;
            }
            aimedTime = time;
        }
        return VolleyFeeder.wheelReady(wheel, target, time - aimedTime);
    }

    // ---------- Telemetry ----------

    @Override
    String flywheelStatus() {
        return String.format("%s %.0f%%, load %.0f%%, spin-up time %.2f s%s", wheel.mode(), wheel.power() * 100,
                wheel.load() * 100, wheel.tau(), wheel.tauMeasured() ? "" : " (not measured yet)");
    }

    @Override
    protected String lockStatus() {
        return aim.state().toString();
    }

    @Override
    protected void extraTelemetry() {
        super.extraTelemetry();
        telemetry.addLine();
        telemetry.addData("Hive", hive.status() + (hive.tipping(now()) ? "  TIPPING" : ""));
        if (hiveKnown()) {
            telemetry.addData("Shot", "%.1f in, %.0f deg to the side, off by %.1f of %.1f deg allowed",
                    hive.distance(robot()), Math.toDegrees(hive.sideAngle(robot())),
                    Math.abs(Math.toDegrees(headingErrorRad)), Math.toDegrees(hitWindow()));
        }
        telemetry.addData("One-tap shot", autoFiring ? "SHOOTING" : autoShot ? "lining up" : "tap A");
        telemetry.addData("Last volley", lastVolley);
    }

    @Override
    protected void addGraphs(TelemetryPacket packet) {
        super.addGraphs(packet);
        packet.put("Flywheel Power % (est)", 100 * wheel.power());
        packet.put("Brain mode (0 off 1 boost 2 hold 3 brake 4 no encoder)", wheel.mode().ordinal());
        packet.put("Brain speed RPM", wheel.speed() * 60 / 28);
        packet.put("Brain load %", 100 * wheel.load());
        packet.put("Brain ball hits", wheel.hits());
        packet.put("Feeding (0/1)", feeder.push() ? 1 : 0);
        packet.put("Aim window deg", Math.toDegrees(hitWindow()));
    }
}
