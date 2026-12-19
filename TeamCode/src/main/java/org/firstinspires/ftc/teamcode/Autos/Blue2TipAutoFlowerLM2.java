package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Blue2TipAuto, parking on the RIGHT half of our park zone as our drivers see it (the far end).
@Autonomous(name = "Blue2TipAutoFlowerLM2", group = "LM1", preselectTeleOp = "BlueLimelightOnlyTeleop")
public class Blue2TipAutoFlowerLM2 extends Blue2TipAuto {
    @Override
    protected boolean parkOnRight() {
        return true;
    }
}
