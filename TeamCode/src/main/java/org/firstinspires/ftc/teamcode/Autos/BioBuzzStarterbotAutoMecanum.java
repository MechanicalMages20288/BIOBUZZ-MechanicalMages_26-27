/*
 * Copyright (c) 2026 Base 10 Assets, LLC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of NAME nor the names of its contributors may be used to
 * endorse or promote products derived from this software without specific prior
 * written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.Autos;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Java.Field.AutoPoseTracker;
import org.firstinspires.ftc.teamcode.Java.Shooter.HybridFlywheel;
import org.firstinspires.ftc.teamcode.Java.Shooter.LauncherVoltageComp;

/*
 * Autonomous for the goBILDA StarterBot with MECANUM wheels (BIOBUZZ 2026-2027).
 * Adapted from the tank-drive StarterBotAuto.
 *
 * The robot starts against the alliance wall facing the hive, launches its projectiles, then
 * parks in its alliance's loading zone (see the "Park path" notes below).
 * Hardware names and motor directions match BasicTeleopLM1.
 *
 * The drive motors have no encoders, so every move is TIMED: the wheels run at a set power
 * for a set number of seconds. Distances change with battery level and floor grip, so tune
 * the seconds on the real field.
 */

@Autonomous(name = "Mec BioBuzz StarterBot Auto", group = "StarterBot")
//@Disabled
public class BioBuzzStarterbotAutoMecanum extends OpMode {

    /*
     * Launcher speeds in encoder ticks per second (same units as the teleop).
     * 1650 ticks/s is about 3540 RPM. Tuned with FlywheelPIDFTuner.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1515; // was 1540 (-25)
    public final int LAUNCHER_MIN_VELOCITY = 1525; // was 1550 (-25)

    /*
     * Start feeding once the launcher is at speed, OR after this many seconds of spin-up,
     * whichever comes first. The time fallback means the auto still shoots if the launcher
     * encoder isn't reading.
     */
    final double SPIN_UP_SECONDS = 2;

    /*
     * Transfer roller power used to feed the launcher. Same as the teleop's left bumper.
     * Flip to -1 if the rollers push balls the wrong way.
     */
    final double TRANSFER_FEED_POWER = 1;

    // Intake power while firing, same as the teleop.
    final double INTAKE_FIRE_POWER = 1;

    // How long (seconds) to spend launching before driving away.
    final double LAUNCH_SECONDS = 10;

    /*
     * Park path, after launching:
     *   1. STRAIGHT:    drive straight at 0.9 power for 2.3 seconds.
     *   2. STRAFE_LEFT: strafe left for 3 seconds.
     *
     * Directions here are as seen on the field. In testing, the robot moved opposite to the
     * code's "forward" and "left", so STRAIGHT uses negative drive power and STRAFE_LEFT uses
     * positive strafe power. If a move goes the wrong way, flip the sign of its power.
     * Timed moves depend on battery charge and floor grip, so tune the seconds on the field.
     */
    final double STRAIGHT_POWER = -0.9;
    final double STRAIGHT_SECONDS = 2.3;
    final double STRAFE_LEFT_POWER = 0.4;
    final double STRAFE_LEFT_SECONDS = 3;

    double intakePower = 0;

    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();

    // Tracks position with the Pinpoint and hands it to RedTeleopLM2 / BlueTeleopLM2.
    private AutoPoseTracker poseTracker;

    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private LauncherVoltageComp launcherVoltage;
    // No boost here: this auto never had one, so the old control stays plain PIDF.
    private final HybridFlywheel flywheelControl = new HybridFlywheel(0);
    private DcMotor intake = null;
    private DcMotor transfer = null;

    // Whether the current timed move has started (and its timer been reset) yet.
    private boolean moveStarted = false;

    private enum AutonomousState {
        LAUNCH,
        STRAIGHT,
        STRAFE_LEFT,
        COMPLETE
    }

    private AutonomousState autonomousState;

    @Override
    public void init() {
        autonomousState = AutonomousState.LAUNCH;

        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        // Reverse in code (not by swapping wires) so the motor and its encoder stay matched.
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        // FORWARD on the new robot (the old one was REVERSE): positive power feeds balls toward the flywheel (same as the teleop).
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        // Same directions as the mecanum teleop.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * No drive encoders, so run the wheels on plain power. (RUN_USING_ENCODER without an
         * encoder plugged in would make the motors run at full speed.)
         */
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        transfer.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Launcher PIDF (40, 0, 0, 14.4) with battery voltage compensation on F.
        launcherVoltage = new LauncherVoltageComp(hardwareMap, launcher);


        poseTracker = new AutoPoseTracker(hardwareMap);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        // Pick the alliance during INIT: gamepad 1 X = Blue, B = Red (default Red).
        poseTracker.selectAlliance(gamepad1, telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        poseTracker.start();
    }

    @Override
    public void loop() {
        launcherVoltage.update();
        poseTracker.update();
        intakePower = 0;

        switch (autonomousState) {
            case LAUNCH:
                launch(true);
                if (autoTimer.seconds() > LAUNCH_SECONDS) {
                    launch(false);
                    intakePower = 0;
                    autonomousState = AutonomousState.STRAIGHT;
                }
                break;
            case STRAIGHT:
                if (drive(STRAIGHT_POWER, STRAIGHT_SECONDS)) {
                    autonomousState = AutonomousState.STRAFE_LEFT;
                }
                break;
            case STRAFE_LEFT:
                if (strafe(STRAFE_LEFT_POWER, STRAFE_LEFT_SECONDS)) {
                    autonomousState = AutonomousState.COMPLETE;
                }
                break;
            case COMPLETE:
                stopDrive();
                telemetry.addLine("Auto Complete!");
                break;
        }

        intake.setPower(intakePower);

        telemetry.addData("AutoState", autonomousState);
        telemetry.addData("Auto time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Launcher velocity", "target %d, actual %.0f ticks/s",
                LAUNCHER_TARGET_VELOCITY, launcher.getVelocity());
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.0f deg (%s)",
                poseTracker.pose().x(), poseTracker.pose().y(),
                Math.toDegrees(poseTracker.pose().heading()), poseTracker.alliance());
        telemetry.update();
    }

    @Override
    public void stop() {
        poseTracker.update();
        stopDrive();
        launcher.setVelocity(0);
        transfer.setPower(0);
    }

    void launch(boolean input) {
        if (input) {
            flywheelControl.drive(launcher, launcherVoltage, LAUNCHER_TARGET_VELOCITY, launcher.getVelocity(), false);
        } else {
            launcher.setVelocity(0);
        }

        boolean readyToFeed = launcher.getVelocity() > LAUNCHER_MIN_VELOCITY
                || autoTimer.seconds() > SPIN_UP_SECONDS;

        if (input && readyToFeed) {
            // Firing runs every stage: intake + transfer, same as the teleop.
            transfer.setPower(TRANSFER_FEED_POWER);
            intakePower = INTAKE_FIRE_POWER;
        } else {
            transfer.setPower(0);
        }
    }

    /**
     * Drive straight. Positive power = forward, negative = backward.
     * @return true once the move has run for the given seconds (motors are then stopped).
     */
    boolean drive(double power, double seconds) {
        return timedMove(power, power, power, power, seconds);
    }

    /**
     * Strafe sideways. Positive power = right, negative = left.
     * Matches the teleop: the left side's strafe signs are flipped because this robot's left
     * front/back motors are swapped (LF -, RF -, LB +, RB +).
     */
    boolean strafe(double power, double seconds) {
        return timedMove(-power, -power, power, power, seconds);
    }

    /**
     * Rotate in place. Positive power = counterclockwise (left), negative = clockwise.
     */
    boolean rotate(double power, double seconds) {
        return timedMove(-power, power, -power, power, seconds);
    }

    /*
     * Runs all four wheels at the given powers. On the first call of a move it starts the
     * timer; once the time is up it stops the wheels, readies the next move, and returns true.
     */
    boolean timedMove(double lf, double rf, double lb, double rb, double seconds) {
        if (!moveStarted) {
            moveTimer.reset();
            moveStarted = true;
        }

        if (moveTimer.seconds() < seconds) {
            leftFrontDrive.setPower(lf);
            rightFrontDrive.setPower(rf);
            leftBackDrive.setPower(lb);
            rightBackDrive.setPower(rb);
            return false;
        }

        stopDrive();
        moveStarted = false;
        return true;
    }

    void stopDrive() {
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }
}
