package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Blue 3 tip auto, garden last:
 *   1st tip: preloads.
 *   2nd tip: side flower + far shot, top flower + far shot.
 *   3rd tip: the partner's 4 preloads + shot, garden + shot (a shot after each: at most 4 balls may
 *            be held, rule G407).
 * Then it pushes the partner into the park zone with our back. Same start, hive checks and partner
 * placement as Blue3TipAutoLM3. Logic is in PedroAutoLM1.
 */
@Autonomous(name = "Blue3TipGardenLastLM3", group = "LM3", preselectTeleOp = "BlueTeleopLM3")
public class Blue3TipGardenLastLM3 extends BlueHiveCheck2xFlowerAutoLM1 {
    @Override
    protected boolean threeTip() {
        return true;
    }
}
