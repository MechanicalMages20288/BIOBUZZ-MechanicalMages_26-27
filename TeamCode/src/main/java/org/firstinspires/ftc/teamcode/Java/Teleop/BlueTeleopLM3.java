package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Blue alliance. Everything is in TeleopLM3.
@TeleOp(name = "BlueTeleopLM3", group = "LM3")
public class BlueTeleopLM3 extends TeleopLM3 {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.BLUE;
    }
}
