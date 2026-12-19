package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Red alliance teleop, aim and speed straight from the hive tags, odometry as the backup. Logic is in LimelightTagAimTeleop.
@TeleOp(name = "RedLimelightOnlyTeleop", group = "LM2")
public class RedLimelightOnlyTeleop extends LimelightTagAimTeleop {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.RED;
    }
}
