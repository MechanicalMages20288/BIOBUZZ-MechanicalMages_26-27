package org.firstinspires.ftc.teamcode.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Finds one brake servo's ON (braking) and OFF (released) positions. Shared code for
 * BrakeLeftTuner and BrakeRightTuner, which only say which servo to move.
 *
 * The servo does NOT move at INIT or START. The first D-pad press sends it to START_POSITION,
 * then each press nudges it. Read the position off the telemetry.
 *
 * GAMEPAD 1 CONTROLS
 *   D-pad up / down      +/- 0.01  (big steps)
 *   D-pad right / left   +/- 0.001 (fine steps)
 *   A / B                save the current position as brake ON / brake OFF
 *   Y / X                go to the saved ON / OFF (to check them)
 *
 * Saved positions are lost when the OpMode stops: write them down.
 */
public abstract class BrakePositionTuner extends OpMode {

    // Where the servo goes on the first D-pad press.
    static final double START_POSITION = 0.5;
    static final double BIG_STEP = 0.01;
    static final double FINE_STEP = 0.001;

    // Name of the servo in the robot configuration.
    protected abstract String servoName();

    private Servo servo;
    private double position = START_POSITION;
    private boolean moved = false; // false until the first move, so nothing jumps at START
    private double savedOn = Double.NaN;
    private double savedOff = Double.NaN;

    // Last loop's buttons, so one tap = one step.
    private boolean prevUp, prevDown, prevRight, prevLeft;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, servoName());
        telemetry.addData("Servo", servoName());
        telemetry.addLine("Ready. It won't move until you press the D-pad.");
    }

    @Override
    public void loop() {
        double step = 0;
        if (gamepad1.dpad_up && !prevUp) step += BIG_STEP;
        if (gamepad1.dpad_down && !prevDown) step -= BIG_STEP;
        if (gamepad1.dpad_right && !prevRight) step += FINE_STEP;
        if (gamepad1.dpad_left && !prevLeft) step -= FINE_STEP;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevRight = gamepad1.dpad_right;
        prevLeft = gamepad1.dpad_left;

        if (step != 0) {
            if (moved) {
                position = Math.max(0, Math.min(1, position + step));
            }
            moved = true;
        }
        if (moved) {
            if (gamepad1.a) savedOn = position;
            if (gamepad1.b) savedOff = position;
            if (gamepad1.y && !Double.isNaN(savedOn)) position = savedOn;
            if (gamepad1.x && !Double.isNaN(savedOff)) position = savedOff;
            servo.setPosition(position);
        }

        telemetry.addData("Servo", servoName());
        telemetry.addData("Position", moved ? String.format("%.3f", position)
                : String.format("not moved yet (first D-pad press goes to %.3f)", START_POSITION));
        telemetry.addData("Saved ON", Double.isNaN(savedOn) ? "not set (press A)" : String.format("%.3f", savedOn));
        telemetry.addData("Saved OFF", Double.isNaN(savedOff) ? "not set (press B)" : String.format("%.3f", savedOff));
        telemetry.addLine();
        telemetry.addLine("D-pad up/down 0.01 | right/left 0.001");
        telemetry.addLine("A save ON | B save OFF | Y go ON | X go OFF");
    }
}
