package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

/*
 * Red far-wall auto WITH the flower: same tag wait and preload shot as RedFarWallAutoLM1,
 * then intakes from the flower near the far wall, comes back to the same spot, shoots again
 * and parks. Logic is in FarWallTagAutoLM1.
 */
@Autonomous(name = "RedFarWallFlowerAutoLM1", group = "LM1", preselectTeleOp = "LimelightOnlyTeleopRedLM1")
public class RedFarWallFlowerAutoLM1 extends FarWallTagAutoLM1 {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.RED;
    }

    @Override
    protected boolean flowerAfterPreloads() {
        return true;
    }
}
