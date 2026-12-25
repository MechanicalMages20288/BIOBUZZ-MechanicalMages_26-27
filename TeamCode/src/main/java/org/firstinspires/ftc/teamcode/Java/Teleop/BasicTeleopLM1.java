/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.Java.Teleop;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import org.firstinspires.ftc.teamcode.Java.Dashboard.RobotGraphs;
import org.firstinspires.ftc.teamcode.Java.Shooter.BallCounter;
import org.firstinspires.ftc.teamcode.Java.Shooter.HybridFlywheel;
import org.firstinspires.ftc.teamcode.Java.Shooter.FlywheelSpeedModel;
import org.firstinspires.ftc.teamcode.Java.Shooter.LauncherVoltageComp;
import org.firstinspires.ftc.teamcode.Java.Telemetry.LiveGraphs;

/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot with Mecanum
 * Wheels for the 2026-2027 FIRST® Tech Challenge. On top of a mecanum wheel drivetrain, it uses
 * one motor driving an intake roller, one motor driving transfer rollers that feed the launcher,
 * and a high-speed launcher motor.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a launcher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */

/*
 * BasicTeleopLM1: driver control with no odometry. RedTeleopLM3 / BlueTeleopLM3 build on this
 * class (through AimTeleopLM1) and add hive auto-aim; they change turning via turnCommand().
 */
// Not on the Driver Station: shared code that RedTeleopLM3 / BlueTeleopLM3 are built on.
public class BasicTeleopLM1 extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    DcMotorEx launcher = null;
    LauncherVoltageComp launcherVoltage;
    protected RobotGraphs graphs; // FTC Dashboard graphs
    private DcMotor intake = null;
    DcMotor transfer = null;
    private Servo flowerServo = null;
    private GoBildaPinpointDriver pinpoint = null;

    /*
     * PINPOINT ODOMETRY SETUP - measure these on the robot.
     * Offsets are how far each pod is from the robot's center (the point we track), in mm:
     *   X_POD_OFFSET: how far LEFT of center the forward-facing (X) pod is. Right of center = negative.
     *   Y_POD_OFFSET: how far FORWARD of center the sideways (Y) pod is. Behind center = negative.
     */
    final double X_POD_OFFSET_MM = 152.4;  // X pod is 6 in left of center
    final double Y_POD_OFFSET_MM = -127.0; // Y pod is 5 in behind center

    /*
     * GAMEPAD 2 (operator) CONTROLS
     *   A (hold)              intake: intake motor, with the transfer at half speed in reverse
     *   B (hold)              outtake: intake AND transfer in reverse (also clears jams)
     *   Right trigger (hold)  FIRE: intake + transfer together, feeding balls into the flywheel
     *   D-pad right / left    flywheel speed +25 / -25 ticks/s
     *   D-pad up              flywheel speed +100 ticks/s
     *   D-pad down            reset flywheel speed to the default (1425)
     *   X (tap)               flower servo: toggle UP / DOWN (starts UP)
     * The flywheel spins the whole time teleop is running.
     */

    // Intake motor power for A (intake) and B (outtake).
    public final double INTAKE_POWER = 1;
    public final double OUTTAKE_POWER = -1;

    /*
     * Power for the transfer rollers when firing. If the rollers push balls the wrong way,
     * flip this to -1.
     */
    public final double TRANSFER_FEED_POWER = 1;

    // Transfer power while outtaking with B (opposite of feeding).
    public final double TRANSFER_OUTTAKE_POWER = -TRANSFER_FEED_POWER;

    // Transfer power while intaking with A: half speed backward, so balls stay below the flywheel.
    public static double TRANSFER_INTAKE_POWER = -0.5;

    // When not firing or outtaking, the transfer turns slowly BACKWARD so balls can't slip
    // through to the flywheel (same as the auto). Negative = backward.
    public static double TRANSFER_HOLD_POWER = 0; // slow reverse hold turned off (was -0.1)

    // Intake power while firing, so the intake also pushes balls up into the transfer.
    public final double INTAKE_FIRE_POWER = 1;

    // How far the right trigger must be pulled to fire.
    public final double FIRE_TRIGGER_THRESHOLD = 0.5;


    /*
     * Launcher speeds, all in encoder ticks per second. The encoder counts 28 ticks per motor
     * revolution, so RPM = ticks/s * 60 / 28 (1650 ticks/s is about 3540 RPM).
     *
     * LAUNCHER_MAX_VELOCITY: HARD CAP, 4000 RPM (1866 ticks/s). No teleop asks for more, and if the
     * wheel ever spins faster than this its power is cut.
     */
    public static final int LAUNCHER_MAX_RPM = 4000;
    public static final int LAUNCHER_MAX_VELOCITY = LAUNCHER_MAX_RPM * 28 / 60; // 1866
    // 1500 = tested good shot from ~29 in (launcher to goal), with F = 14.4. HybridFlywheel keeps
    // 4-ball bursts even.
    // Plus the blanket trim in FlywheelSpeedModel (-75), so 1425.
    public final int LAUNCHER_DEFAULT_VELOCITY = 1500 + FlywheelSpeedModel.BLANKET_TRIM_TPS;
    public int launcherTargetVelocity = LAUNCHER_DEFAULT_VELOCITY;

    // Raises the flywheel target during a burst so balls 2-4 land with ball 1.
    // Boost used only when HybridFlywheel.ENABLED is false (old control).
    public static double TELEOP_FIRE_FEEDFORWARD = 390;
    final HybridFlywheel flywheelControl = volley(new HybridFlywheel(TELEOP_FIRE_FEEDFORWARD));

    // Same volley mode as the autos: hold near target, full power the whole time firing.
    private static HybridFlywheel volley(HybridFlywheel control) {
        control.volleyMode = true;
        return control;
    }
    public final int LAUNCHER_MIN_VELOCITY = 1000;

    // Counts as "at speed" from this far under the target to this far over it (ticks/s).
    public static int READY_UNDER_TPS = 50;
    public static int READY_OVER_TPS = 60;

    // Each tap of d-pad right/left changes the target by the small step; up adds the big step.
    public final int LAUNCHER_VELOCITY_STEP = 25;
    public final int LAUNCHER_VELOCITY_BIG_STEP = 100;

    // Last loop's d-pad state, so one tap changes the target once.
    boolean dpadRightWasDown = false;
    boolean dpadLeftWasDown = false;
    boolean dpadUpWasDown = false;
    boolean dpadDownWasDown = false;

    /*
     * FLOWER SERVO (Axon). Positions found with the Servo Position Tuner.
     * The name must match the robot configuration.
     */
    public static String FLOWER_SERVO_NAME = "servo";
    public static double FLOWER_UP_POSITION = 0.641;
    public static double FLOWER_DOWN_POSITION = 0.018;
    boolean flowerDown = false;
    boolean xWasDown = false;

    // Whether the launcher is at its target velocity, updated every loop in launch().
    boolean launcherAtSpeed = false;


    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Create a variable to set to the intake.
    double intakePower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftFrontDrive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightFrontDrive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftBackDrive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightBackDrive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        // Reverse in code (not by swapping wires) so the motor and its encoder stay matched.
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        flowerServo = hardwareMap.get(Servo.class, FLOWER_SERVO_NAME);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        // FORWARD on the new robot (the old one was REVERSE): positive power feeds balls toward the flywheel.
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        transfer.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Launcher PIDF (40, 0, 0, 14.4) with battery voltage compensation on F.
        launcherVoltage = new LauncherVoltageComp(hardwareMap, launcher);
        graphs = new RobotGraphs(hardwareMap);

        /*
         * Pinpoint odometry computer. The name must match the robot configuration.
         * Pod type: goBILDA_4_BAR_POD or goBILDA_SWINGARM_POD, whichever is on the robot.
         * Directions: the X pod must count UP when the robot drives forward, and the Y pod must
         * count UP when the robot strafes LEFT. If one counts the wrong way, flip it to REVERSED.
         */
        if (usePinpoint()) {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                          GoBildaPinpointDriver.EncoderDirection.FORWARD);
            // Sets position to (0, 0) and heading to 0, and recalibrates the IMU. Robot must be still during INIT.
            pinpoint.resetPosAndIMU();
        }

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
        // Servo doesn't move until START, so it never jumps while the robot is being set up.
        flowerDown = false;
        flowerServo.setPosition(FLOWER_UP_POSITION);
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Here we call a function called mecanumDrive. The mecanumDrive function takes the input from
         * the joysticks, and applies power to the drive motors to move the robot as requested
         * by the driver. Moving the left joystick forwards/back moves all motors forwards/back,
         * moving the right joystick left/right rotates the robot clockwise or counterclockwise,
         * and moving the left joystick left moves the motors in the right way to create a sideways
         * "strafe" movement. Combinations of these inputs can be used to create more complex maneuvers.
         * Note, moving the joystick forward on most gamepads results in a negative signal, so
         * we invert it before passing it to the function.
         */
        // Tiny stick values (resting drift) count as zero so the robot doesn't creep on its own.
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = turnCommand(forward, strafe, gamepad1.right_stick_x);
        // Gamepad 2 bumpers: small aim nudge while held (left bumper turns left, right turns right).
        if (gamepad2.left_bumper) {
            rotate -= NUDGE_TURN_POWER;
        }
        if (gamepad2.right_bumper) {
            rotate += NUDGE_TURN_POWER;
        }
        mecanumDrive(forward, strafe, rotate);

        /*
         * Intake: hold A to intake, B to outtake. The transfer is handled in launch(): it runs
         * forward when firing (right trigger) and in reverse with B.
         */
        if (gamepad2.a) {
            intakePower = INTAKE_POWER;
        } else if (gamepad2.b) {
            intakePower = OUTTAKE_POWER;
        } else {
            intakePower = 0;
        }

        // D-pad adjusts the flywheel target: right/left small steps, up big step, down resets.
        if (gamepad2.dpad_right && !dpadRightWasDown) {
            changeLauncherTarget(LAUNCHER_VELOCITY_STEP);
        }
        if (gamepad2.dpad_left && !dpadLeftWasDown) {
            changeLauncherTarget(-LAUNCHER_VELOCITY_STEP);
        }
        if (gamepad2.dpad_up && !dpadUpWasDown) {
            changeLauncherTarget(LAUNCHER_VELOCITY_BIG_STEP);
        }
        if (gamepad2.dpad_down && !dpadDownWasDown) {
            launcherTargetVelocity = LAUNCHER_DEFAULT_VELOCITY;
        }
        dpadRightWasDown = gamepad2.dpad_right;
        dpadLeftWasDown = gamepad2.dpad_left;
        dpadUpWasDown = gamepad2.dpad_up;
        dpadDownWasDown = gamepad2.dpad_down;

        launch();
        countBalls();
        showBalls();

        // Flower servo: gamepad 2 X toggles up / down.
        if (gamepad2.x && !xWasDown) {
            flowerDown = !flowerDown;
        }
        xWasDown = gamepad2.x;
        flowerServo.setPosition(flowerDown ? FLOWER_DOWN_POSITION : FLOWER_UP_POSITION);
        telemetry.addData("Flower", flowerDown ? "DOWN (%.2f)" : "UP (%.2f)",
                flowerDown ? FLOWER_DOWN_POSITION : FLOWER_UP_POSITION);

        /*
         * Launcher status, shown first so it's at the top of the Driver Station screen.
         * launcherAtSpeed was just updated inside launch(), so it reflects this loop.
         */
        telemetry.addData("Shooter", launcherAtSpeed ? "READY TO FIRE" : "NOT READY");
        telemetry.addData("Target velocity", "%.0f RPM (%d ticks/s)",
                LiveGraphs.toRpm(cappedTarget()), cappedTarget());
        telemetry.addData("Actual velocity", "%.0f RPM (%.0f ticks/s)",
                LiveGraphs.toRpm(actual), actual);
        telemetry.addData("Voltage comp", launcherVoltage.status());
        telemetry.addData("Flywheel control", flywheelStatus());
        if (!Double.isNaN(flywheelControl.lowestLastBurst())) {
            telemetry.addData("Last burst", "lowest %.0f ticks/s (started at %.0f)",
                    flywheelControl.lowestLastBurst(), flywheelControl.readySpeed());
        }

        intake.setPower(intakePower);

        /*
         * Odometry: read the Pinpoint every loop and show where the robot is and which way it faces.
         * Heading is 0 in the direction the robot faced at INIT; turning left (counterclockwise)
         * is positive, turning right is negative, from -180 to 180.
         * Gamepad 1 BACK resets position to (0, 0) and heading to 0 without recalibrating the IMU.
         */
        if (usePinpoint()) {
            if (gamepad1.back && hasBackAndY()) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
            }
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            telemetry.addData("Position", "X %.1f in, Y %.1f in", pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
            telemetry.addData("Heading", "%.1f deg", pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        }

        /*
         * Show motor powers on the Driver Station via telemetry.
         */
        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);

        // FTC Dashboard graphs: http://192.168.43.1:8080/dash
        TelemetryPacket packet = graphs.begin();
        addGraphs(packet);
        graphs.send(packet);
    }

    // Values graphed on FTC Dashboard. The other teleops override this to add theirs.
    protected void addGraphs(TelemetryPacket packet) {
        graphs.addFlywheel(packet, cappedTarget(), commanded, actual, firing, flywheelControl, launcherVoltage);
        packet.put("Power leftFrontDrive", leftFrontPower);
        packet.put("Power rightFrontDrive", rightFrontPower);
        packet.put("Power leftBackDrive", leftBackPower);
        packet.put("Power rightBackDrive", rightBackPower);
        packet.put("Power intake", intakePower);
        packet.put("Power transfer", transferPower);
        if (BallCounter.ENABLED) {
            packet.put("Balls predicted", ballCounter.balls());
            packet.put("Balls amps", ballCounter.amps());
            if (!Double.isNaN(ballCounter.triggerAmps())) { // not known until A has been held a moment
                packet.put("Balls trigger amps", ballCounter.triggerAmps());
            }
        }
        packet.put("Flower servo", flowerDown ? FLOWER_DOWN_POSITION : FLOWER_UP_POSITION);
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        transfer.setPower(0);
    }

    /*
     * Turning power for this loop. The basic teleop just uses the driver's right stick.
     * AimTeleopLM1 overrides this to turn the robot toward the hive while auto-aim is on.
     * Positive = turn clockwise (right), same as pushing the right stick right.
     */
    // Stick values smaller than this count as zero (stops slow creeping from stick drift).
    public static double STICK_DEADBAND = 0.05;

    protected static double deadband(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0 : value;
    }

    protected double turnCommand(double forward, double strafe, double driverTurn) {
        return driverTurn;
    }

    /*
     * Whether this teleop uses the Pinpoint at all. The Limelight-only teleops return false,
     * so the Pinpoint is never opened, reset or read.
     */
    protected boolean usePinpoint() {
        return true;
    }

    // Gamepad 1 BACK (zero the position) and gamepad 2 Y (auto / manual speed). NewRapidFireTeleop has neither.
    boolean hasBackAndY() {
        return true;
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        /*
         * Standard Mecanum Drive Kinematics:
         * Diagonal pairs (Front-Left & Back-Right) share the same strafe sign (+strafe).
         * Diagonal pairs (Front-Right & Back-Left) share the opposite strafe sign (-strafe).
         */
        leftFrontPower  = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower   = forward - strafe + rotate;
        rightBackPower  = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    // This loop's flywheel numbers, kept for telemetry and the dashboard graphs.
    boolean firing = false;
    double actual = 0;   // measured speed, ticks/s (read from the hub once per loop)
    int commanded = 0;   // speed sent to the motor, ticks/s
    double transferPower = 0;

    // Predicts how many balls are in the robot from motor current (see BallCounter).
    final BallCounter ballCounter = new BallCounter();

    // The first line on the Driver Station.
    void showBalls() {
        telemetry.addData("Balls (predicted)", ballCounter.status());
    }

    private void countBalls() {
        if (!BallCounter.ENABLED) {
            return;
        }
        BallCounter.Action action = firing ? BallCounter.Action.FIRING
                : gamepad2.b ? BallCounter.Action.OUTTAKING
                : gamepad2.a ? BallCounter.Action.INTAKING
                : BallCounter.Action.IDLE;
        // The current is only needed (and only read from the hub) while intaking.
        double amps = action == BallCounter.Action.INTAKING
                ? graphs.readNow(BallCounter.USE_TRANSFER_MOTOR ? "transfer" : "intake") : 0;
        ballCounter.update(System.nanoTime() / 1e9, action, amps, actual);
    }

    // One telemetry line about the flywheel control (TeleopLM3 has its own).
    String flywheelStatus() {
        return flywheelControl.status();
    }

    void launch() {
        firing = gamepad2.right_trigger > FIRE_TRIGGER_THRESHOLD;
        actual = launcher.getVelocity();

        /*
         * Keep the launcher spinning at the target velocity the whole time teleop is running.
         * HybridFlywheel runs the motor: bang-bang now (full power below the target, a steady
         * holding power above it). Set HybridFlywheel.BANG_BANG to false for the PIDF hybrid.
         */
        launcherVoltage.update();
        commanded = flywheelControl.drive(launcher, launcherVoltage, cappedTarget(), actual, firing);
        // Hard cap: over 4000 RPM, no power (bang-bang control, the one used now).
        if (HybridFlywheel.BANG_BANG && actual > LAUNCHER_MAX_VELOCITY) {
            launcher.setPower(0);
        }

        // Check whether the launcher is at its target velocity (shown on telemetry as ready/not ready).
        double speedError = actual - cappedTarget();
        launcherAtSpeed = speedError >= -READY_UNDER_TPS && speedError <= READY_OVER_TPS;

        /*
         * FIRE: hold gamepad 2 right trigger to run every stage (intake + transfer) and push balls
         * into the flywheel. This overrides A/B for the intake while held.
         */
        if (firing && !wasFiring) {
            fireTimer.reset();
            feedStarted = false;
            recovering = false;
            recoverArmed = true;
        }
        wasFiring = firing;
        int target = cappedTarget();
        if (firing && !feedStarted
                && (actual >= target - FEED_START_BELOW_TPS || fireTimer.seconds() > FEED_START_MAX_WAIT)) {
            feedStarted = true;
        }
        if (firing && feedStarted && WAIT_FOR_SPEED) {
            boolean nearTarget = actual >= target - RECOVER_BELOW_TPS;
            if (recovering) {
                // Wheel back up (or waited long enough): feed the next ball.
                if (nearTarget || recoverTimer.seconds() > RECOVER_MAX_WAIT) {
                    recovering = false;
                    recoverArmed = nearTarget; // timed out: don't stop again until it recovers
                }
            } else if (nearTarget) {
                recoverArmed = true;
            } else if (recoverArmed && actual <= target - RECOVER_DIP_TPS) {
                // A ball just left and slowed the wheel: hold the next one until it recovers.
                recovering = true;
                recoverArmed = false;
                recoverTimer.reset();
            }
        } else {
            recovering = false;
        }
        if (firing) {
            // Waiting for speed (first ball, or recovering between balls): hold the transfer still.
            transferPower = (feedStarted && !recovering) ? TRANSFER_FEED_POWER : 0;
            intakePower = INTAKE_FIRE_POWER;
        } else if (gamepad2.b) {
            // Outtake: run the transfer backward too, pushing balls back out (clears jams).
            transferPower = TRANSFER_OUTTAKE_POWER;
        } else if (gamepad2.a) {
            transferPower = TRANSFER_INTAKE_POWER;
        } else {
            transferPower = TRANSFER_HOLD_POWER;
        }
        transfer.setPower(transferPower);
    }

    /*
     * Flywheel target speed actually sent to the launcher, in ticks/s. The basic teleop uses
     * the D-pad-controlled value. AimTeleopLM1 overrides this with distance-based auto speed.
     */
    protected int flywheelTarget() {
        return Math.max(0, launcherTargetVelocity + TELEOP_SHOT_TRIM_TPS);
    }

    // flywheelTarget(), never over the 4000 RPM cap. This is what the launcher is actually sent.
    protected final int cappedTarget() {
        return Math.min(LAUNCHER_MAX_VELOCITY, flywheelTarget());
    }

    // Blanket trim on EVERY teleop shot (manual and auto speed, all LM1 teleops). -75 = 75 slower.
    public static int TELEOP_SHOT_TRIM_TPS = -95;

    // Shooting fixes. Ball 1: when the fire trigger is pressed, the transfer waits until the
    // flywheel is no more than FEED_START_BELOW_TPS under target (at most FEED_START_MAX_WAIT s).
    // Last ball short: WAIT FOR SPEED before every ball. When a ball leaves, the flywheel dips;
    // once it's RECOVER_DIP_TPS or more under target, the transfer stops until the flywheel is
    // back within RECOVER_BELOW_TPS of target (at most RECOVER_MAX_WAIT s), then feeds the next.
    public static double FEED_START_BELOW_TPS = 10;
    public static double FEED_START_MAX_WAIT = 0.5;
    public static boolean WAIT_FOR_SPEED = true;
    public static double RECOVER_DIP_TPS = 40;
    public static double RECOVER_BELOW_TPS = 10;
    public static double RECOVER_MAX_WAIT = 0.25;

    private final ElapsedTime fireTimer = new ElapsedTime();
    private final ElapsedTime recoverTimer = new ElapsedTime();
    private boolean wasFiring = false;
    private boolean feedStarted = false;
    private boolean recovering = false;
    private boolean recoverArmed = true; // re-armed once the wheel is back near target

    // Gamepad 2 bumpers turn the robot slowly at this power while held (fine aim adjust).
    public static double NUDGE_TURN_POWER = 0.2;

    // Change the flywheel target, kept between 0 and the max.
    void changeLauncherTarget(int amount) {
        launcherTargetVelocity = Math.max(0, Math.min(launcherTargetVelocity + amount, LAUNCHER_MAX_VELOCITY));
    }
}