package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Red alliance teleop, position from the Limelight ONLY (no odometry). Logic is in LimelightOnlyAimTeleopLM1.
@TeleOp(name = "RedTeleopLM2", group = "LM2")
public class RedTeleopLM2 extends LimelightOnlyAimTeleopLM1 {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.RED;
    }
}
