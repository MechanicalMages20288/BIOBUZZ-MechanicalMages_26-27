package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Red alliance. RedLimelightOnlyTeleop, but the flywheel idles at 1400 until A is tapped with tags in view. Logic is in NewLimelightOnlyTeleop.
@TeleOp(name = "NEW RedLimelightOnlyTeleop", group = "LM2")
public class NewRedLimelightOnlyTeleop extends NewLimelightOnlyTeleop {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.RED;
    }
}
