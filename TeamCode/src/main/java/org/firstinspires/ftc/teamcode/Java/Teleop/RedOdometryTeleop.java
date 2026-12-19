package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Red alliance teleop: odometry for everything, relocalized by every tag, one-tap lock-on aim. Logic is in OdometryAimTeleop.
@TeleOp(name = "RedOdometryTeleop", group = "LM2")
public class RedOdometryTeleop extends OdometryAimTeleop {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.RED;
    }
}
