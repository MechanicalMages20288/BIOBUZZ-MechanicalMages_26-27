package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

/*
 * Blue far-wall auto WITH the flower: same tag wait and preload shot as BlueFarWallAutoLM1,
 * then intakes from the flower near the far wall, comes back to the same spot, shoots again
 * and parks. Logic is in FarWallTagAutoLM1.
 */
@Autonomous(name = "BlueFarWallFlowerAutoLM1", group = "LM1", preselectTeleOp = "LimelightOnlyTeleopBlueLM1")
public class BlueFarWallFlowerAutoLM1 extends FarWallTagAutoLM1 {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.BLUE;
    }

    @Override
    protected boolean flowerAfterPreloads() {
        return true;
    }
}
