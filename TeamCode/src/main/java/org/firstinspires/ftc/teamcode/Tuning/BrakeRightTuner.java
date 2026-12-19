package org.firstinspires.ftc.teamcode.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Position tester for the right brake servo. Controls are in BrakePositionTuner.
@TeleOp(name = "Brake Right Tuner", group = "Tuning")
public class BrakeRightTuner extends BrakePositionTuner {
    @Override
    protected String servoName() {
        return "brakeright";
    }
}
