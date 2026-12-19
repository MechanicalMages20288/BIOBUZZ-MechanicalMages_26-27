package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Red2TipAuto, parking on the LEFT half of our park zone as our drivers see it (the far end).
@Autonomous(name = "Red2TipAutoWallLM2", group = "LM1", preselectTeleOp = "RedLimelightOnlyTeleop")
public class Red2TipAutoWallLM2 extends Red2TipAuto {
    @Override
    protected boolean parkOnRight() {
        return false;
    }
}
