package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

// Blue alliance. Everything is in RapidFireTeleop.
@TeleOp(name = "BlueRapidFire", group = "LM3")
public class BlueRapidFire extends RapidFireTeleop {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.BLUE;
    }
}
