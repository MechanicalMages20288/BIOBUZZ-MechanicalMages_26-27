package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

/*
 * Blue garden + 2 flowers auto WITH the hive check: start next to the garden, shoot the preloads, garden (corner) intake,
 * up the side to the far shot spot, check the far cell is tipped up (tags seen) and shoot,
 * top flower + shoot, down the side to the side flower, back up + shoot, park.
 * Far cell not tipped -> drive down the middle lane, shoot the preload cell from the start,
 * side flower, shoot the preload cell again, park up the side. Logic is in PedroAutoLM1.
 */
@Autonomous(name = "BlueHiveCheckGarden2xFlowerAutoLM1", group = "LM1", preselectTeleOp = "BlueTeleopLM2")
public class BlueHiveCheckGarden2xFlowerAutoLM1 extends PedroAutoLM1 {
    @Override
    protected FieldLM1.Alliance alliance() {
        return FieldLM1.Alliance.BLUE;
    }

    @Override
    protected boolean useHiveCheck() {
        return true;
    }

    @Override
    protected boolean gardenAndBothFlowers() {
        return true;
    }

    @Override
    protected boolean startAtGarden() {
        return true;
    }
}
