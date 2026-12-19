package org.firstinspires.ftc.teamcode.Java.Shooter;

import org.firstinspires.ftc.teamcode.Java.Teleop.BasicTeleopLM1;

import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Feeds one ball at a time, like the teleop: after each ball slows the flywheel, hold the transfer
 * until the flywheel is back near its target (at most RECOVER_MAX_WAIT), then feed the next.
 * Uses the teleop's numbers (BasicTeleopLM1 RECOVER_*). Call reset() when feeding starts, then
 * hold() every loop while feeding.
 */
public class BallByBallFeed {
    private final ElapsedTime recoverTimer = new ElapsedTime();
    private boolean recovering = false;
    private boolean recoverArmed = true;
    private double heldSeconds = 0;

    public void reset() {
        recovering = false;
        recoverArmed = true;
        heldSeconds = 0;
    }

    // true = keep the transfer still this loop.
    public boolean hold(double actual, double target) {
        boolean nearTarget = actual >= target - BasicTeleopLM1.RECOVER_BELOW_TPS;
        if (recovering) {
            if (nearTarget || recoverTimer.seconds() > BasicTeleopLM1.RECOVER_MAX_WAIT) {
                recovering = false;
                heldSeconds += recoverTimer.seconds();
                recoverArmed = nearTarget; // timed out: don't stop again until it recovers
            }
        } else if (nearTarget) {
            recoverArmed = true;
        } else if (recoverArmed && actual <= target - BasicTeleopLM1.RECOVER_DIP_TPS) {
            recovering = true;
            recoverArmed = false;
            recoverTimer.reset();
        }
        return recovering;
    }

    // Total time spent holding: add it to the feed time, so every ball still gets its full feed.
    public double heldSeconds() {
        return heldSeconds;
    }
}
