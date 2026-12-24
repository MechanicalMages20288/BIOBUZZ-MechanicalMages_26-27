package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Red alliance. Everything is in TeleopLM3.
@TeleOp(name = "RedTeleopLM3", group = "LM3")
public class RedTeleopLM3 extends TeleopLM3 {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.RED;
    }
}
