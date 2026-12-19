package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Red2TipAuto, parking on the RIGHT half of our park zone as our drivers see it (the audience end).
@Autonomous(name = "Red2TipAutoFlowerLM2", group = "LM1", preselectTeleOp = "RedLimelightOnlyTeleop")
public class Red2TipAutoFlowerLM2 extends Red2TipAuto {
    @Override
    protected boolean parkOnRight() {
        return true;
    }
}
