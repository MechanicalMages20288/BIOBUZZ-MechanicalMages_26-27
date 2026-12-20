package org.firstinspires.ftc.teamcode.Java.Teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

/*
 * Same as the LimelightOnly teleops (LimelightTagAimTeleop), except for the flywheel speed:
 *   - It idles at IDLE_TPS the whole time, even when tags are in view.
 *   - Tap A (gamepad 1) AND see the hive tags: it goes to the target speed for that distance.
 *     If the tags only show up after the tap, it changes when they show up.
 *   - It stays there until the driver drives away, then goes back to IDLE_TPS. It never changes
 *     while the fire trigger is held.
 * Manual speed (gamepad 2 Y) still works the same and ignores all of this.
 */
@Config
public abstract class NewLimelightOnlyTeleop extends LimelightTagAimTeleop {

    // Flywheel speed (ticks/s) whenever it isn't at a shot's target speed.
    public static int IDLE_TPS = 1400;

    private boolean aimTapped = false;    // A was tapped and the driver hasn't driven away since
    private boolean atShotSpeed = false;  // ...and the tags were seen

    @Override
    protected void onAimTap() {
        super.onAimTap();
        aimTapped = true;
    }

    @Override
    protected void updatePose() {
        super.updatePose(); // reads the tags
        boolean driving = Math.abs(gamepad1.left_stick_x) > STICK_CANCEL
                || Math.abs(gamepad1.left_stick_y) > STICK_CANCEL
                || Math.abs(gamepad1.right_stick_x) > STICK_CANCEL;
        boolean trigger = gamepad2.right_trigger > FIRE_TRIGGER_THRESHOLD;
        if (driving && !aiming && !trigger) {
            aimTapped = false;
            atShotSpeed = false;
        }
        if (aimTapped && !atShotSpeed && !trigger && tagsFresh()) {
            atShotSpeed = true;
            launcherAtSpeed = false; // that was for IDLE_TPS; launch() checks the new speed this loop
        }
    }

    @Override
    protected boolean idling() {
        return autoSpeed && !atShotSpeed;
    }

    @Override
    protected int idleSpeed() {
        return IDLE_TPS;
    }

    @Override
    protected String idleReason() {
        return aimTapped ? "A TAPPED, NO TAGS YET" : "IDLE (tap A)";
    }

    // The robot hasn't driven since the tags were seen, so their last distance is still right.
    @Override
    protected double speedDistance(Pose current) {
        return atShotSpeed ? tagDistance() : super.speedDistance(current);
    }
}
