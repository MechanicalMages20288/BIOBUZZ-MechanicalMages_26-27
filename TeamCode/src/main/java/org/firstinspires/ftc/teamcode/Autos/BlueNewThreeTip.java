package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * New three tip, blue. Same start, partner placement and route as Blue3TipGardenLastUnstuckLM3
 * (preloads, side flower, top flower, partner's 4 balls, garden, push the partner in), plus:
 *   Preloads didn't tip the hive: side flower balls go into the preload cell, then the partner's balls
 *   and the top flower still get a 2nd tip.
 *   Limelight plugged in but seeing no tags at all: carries on as if every tip worked.
 *   Running late: skips the garden and pushes the partner in.
 *   One curve into the garden instead of two moves.
 * Settings are NEW_... in PedroAutoLM1.
 */
@Autonomous(name = "BlueNewThreeTip", group = "LM3", preselectTeleOp = "BlueTeleopLM3")
public class BlueNewThreeTip extends Blue3TipGardenLastUnstuckLM3 {
    @Override
    protected boolean newThreeTip() {
        return true;
    }
}
