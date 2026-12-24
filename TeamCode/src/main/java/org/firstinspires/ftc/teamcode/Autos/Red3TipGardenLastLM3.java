package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Red 3 tip auto, garden last:
 *   1st tip: preloads.
 *   2nd tip: side flower + far shot, top flower + far shot.
 *   3rd tip: the partner's 4 preloads + shot, garden + shot (a shot after each: at most 4 balls may
 *            be held, rule G407).
 * Then it pushes the partner into the park zone with our back. Same start, hive checks and partner
 * placement as Red3TipAutoLM3. Logic is in PedroAutoLM1.
 */
@Autonomous(name = "Red3TipGardenLastLM3", group = "LM3", preselectTeleOp = "RedTeleopLM3")
public class Red3TipGardenLastLM3 extends RedHiveCheck2xFlowerAutoLM1 {
    @Override
    protected boolean threeTip() {
        return true;
    }
}
