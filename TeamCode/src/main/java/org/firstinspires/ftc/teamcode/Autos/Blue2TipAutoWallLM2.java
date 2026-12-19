package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Blue2TipAuto, parking on the LEFT half of our park zone as our drivers see it (the audience end).
@Autonomous(name = "Blue2TipAutoWallLM2", group = "LM1", preselectTeleOp = "BlueLimelightOnlyTeleop")
public class Blue2TipAutoWallLM2 extends Blue2TipAuto {
    @Override
    protected boolean parkOnRight() {
        return false;
    }
}
