package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Blue 3 tip auto: the 2 tip route (preloads, garden + far shot, top flower + far shot), then the
 * partner's 4 preloads, shoot them from the preload spot, side flower, shoot from the preload spot,
 * then push the partner into the park zone with our back.
 * The partner must start where PedroAutoLM1.PARTNER_LINE_UP describes, and stay still.
 */
@Autonomous(name = "Blue3TipAutoLM3", group = "LM3", preselectTeleOp = "BlueTeleopLM3")
public class Blue3TipAutoLM3 extends Blue2TipAuto {
    @Override
    protected boolean threeTip() {
        return true;
    }
}
