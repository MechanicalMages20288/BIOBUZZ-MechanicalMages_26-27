package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Red3TipGardenLastLM3, plus getting unstuck when the robot should be moving but isn't:
 *   At a flower: raise the flower intake a bit and wiggle in (or out), then carry on.
 *   Driving: back off, move over a little, and carry on with the next path. If the next step needs the
 *   robot at the end of this path (a shot or a flower), it first tries the rest of it once more.
 * Settings are STUCK_... and FREE_... in PedroAutoLM1.
 */
@Autonomous(name = "Red3TipGardenLastUnstuckLM3", group = "LM3", preselectTeleOp = "RedTeleopLM3")
public class Red3TipGardenLastUnstuckLM3 extends Red3TipGardenLastLM3 {
    @Override
    protected boolean unstick() {
        return true;
    }
}
