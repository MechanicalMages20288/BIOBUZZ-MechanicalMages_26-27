package org.firstinspires.ftc.teamcode.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Position tester for the left brake servo. Controls are in BrakePositionTuner.
@TeleOp(name = "Brake Left Tuner", group = "Tuning")
public class BrakeLeftTuner extends BrakePositionTuner {
    @Override
    protected String servoName() {
        return "brakeleft";
    }
}
