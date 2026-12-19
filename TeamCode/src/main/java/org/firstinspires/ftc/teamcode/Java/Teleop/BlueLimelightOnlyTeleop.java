package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Blue alliance teleop, aim and speed straight from the hive tags, odometry as the backup. Logic is in LimelightTagAimTeleop.
@TeleOp(name = "BlueLimelightOnlyTeleop", group = "LM2")
public class BlueLimelightOnlyTeleop extends LimelightTagAimTeleop {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.BLUE;
    }
}
