package org.firstinspires.ftc.teamcode.Autos;

import org.firstinspires.ftc.teamcode.Java.Field.FieldLM1;

/*
 * Blue garden + top flower auto WITH the hive check: start at START (58, 12), shoot the preloads, garden (corner) intake,
 * up the side to the far shot spot, check the far cell is tipped up (tags seen) and shoot,
 * top flower + shoot, park. (PedroAutoLM1.SIDE_FLOWER_TRIP = true adds the side flower + shoot before parking.)
 * Far cell not tipped -> drive down the middle lane, shoot the preload cell from the start,
 * side flower, shoot the preload cell again, park up the side. Logic is in PedroAutoLM1.
 * Run Blue2TipAutoWallLM2 or Blue2TipAutoFlowerLM2: they only pick which half of the park zone to park in.
 */
public abstract class Blue2TipAuto extends PedroAutoLM1 {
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
}
