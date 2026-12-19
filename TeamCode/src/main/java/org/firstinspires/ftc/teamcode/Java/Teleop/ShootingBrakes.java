package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;

/*
 * When the two brake servos should be up or down in teleop. AimTeleopLM1 moves the servos.
 *
 * UP all the time, except: an alignment (gamepad 1 A) finishes -> DOWN, to hold the robot still
 * while shooting. Back UP as soon as any of these happens:
 *   - a drive stick moves, gamepad 2 nudges the robot, or A is tapped again
 *   - the fire trigger is released
 *   - MAX_SHOOT_SECONDS have passed since the fire trigger was pressed
 */
@Config
public class ShootingBrakes {

    public static double LEFT_UP = 0.42;
    public static double LEFT_DOWN = 0.52;
    public static double RIGHT_UP = 0.82;
    public static double RIGHT_DOWN = 0.69;
    public static double MAX_SHOOT_SECONDS = 1.0;

    private boolean down = false;
    private boolean wasAligned = false;
    private boolean shooting = false;
    private double shootStart = 0;

    // A was tapped: the robot is about to turn.
    public void aimTapped() {
        down = false;
        wasAligned = false;
    }

    // Call every loop. Returns true if the brakes should be down.
    public boolean update(boolean aligned, boolean moving, boolean trigger, double nowSeconds) {
        if (aligned && !wasAligned) {
            down = true;
            shooting = false;
        }
        wasAligned = aligned;

        if (down && trigger && !shooting) {
            shooting = true;
            shootStart = nowSeconds;
        }
        boolean doneShooting = shooting && (!trigger || nowSeconds - shootStart >= MAX_SHOOT_SECONDS);
        if (moving || doneShooting) {
            down = false;
        }
        return down;
    }
}
