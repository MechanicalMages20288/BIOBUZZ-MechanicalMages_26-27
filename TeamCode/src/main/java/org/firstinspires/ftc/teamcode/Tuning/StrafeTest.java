package org.firstinspires.ftc.teamcode.Tuning;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Finds out why the robot won't strafe. Everything is on gamepad 1. Front = the INTAKE side.
 *
 * PART 1, ROBOT ON A BOX (wheels off the floor). For each of the 4 drive motors:
 *   Hold RIGHT TRIGGER: one wheel spins. While it spins, press the button for the wheel you see:
 *     Y front left    B front right    X back left    A back right    D-pad down: nothing spins
 *   If that wheel is spinning BACKWARD, hold LEFT BUMPER while you press the button.
 *   After 4 wheels the screen says what's wrong. BACK starts over.
 *
 * PART 2, ROBOT ON THE FLOOR with space around it. Hold the D-pad: left / right strafes, up drives
 *   forward. The screen shows how far the odometry says it really moved.
 */
@TeleOp(name = "Strafe Test", group = "Tuning")
public class StrafeTest extends OpMode {

    public static double WHEEL_POWER = 0.3;
    public static double FLOOR_POWER = 0.5;

    // Same names, order and directions as the teleop.
    static final String[] MOTORS = {"leftFrontDrive", "rightFrontDrive", "leftBackDrive", "rightBackDrive"};
    static final String[] CORNERS = {"front left", "front right", "back left", "back right"};
    static final int NOTHING = -1;

    private final DcMotor[] motors = new DcMotor[4];
    private final int[] seen = new int[4];           // which corner spun (or NOTHING)
    private final boolean[] backward = new boolean[4];
    private int step = 0;                            // motor being tested, 4 = done
    private boolean buttonWasDown = false;

    private PinpointLocalizer odometry;
    private Pose start = null;
    private String move = "", moved = "hold the D-pad";

    @Override
    public void init() {
        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, MOTORS[i]);
            motors[i].setDirection(i % 2 == 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        try {
            odometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        } catch (RuntimeException e) {
            odometry = null; // part 1 still works, and part 2 still drives
        }
        telemetry.addLine("PUT THE ROBOT ON A BOX, wheels off the floor. Then press START.");
    }

    @Override
    public void loop() {
        if (gamepad1.back) {
            step = 0;
            moved = "hold the D-pad";
        }
        if (step < 4) {
            testWheels();
        } else {
            testFloor();
        }
    }

    // ---------- Part 1 ----------

    private void testWheels() {
        boolean spinning = gamepad1.right_trigger > 0.5;
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(spinning && i == step ? WHEEL_POWER : 0);
        }

        boolean button = gamepad1.y || gamepad1.b || gamepad1.x || gamepad1.a || gamepad1.dpad_down;
        boolean answered = spinning && button && !buttonWasDown;
        buttonWasDown = button;

        telemetry.addLine("ON A BOX. Front = INTAKE side.");
        telemetry.addData("Wheel", "%d of 4", step + 1);
        telemetry.addLine(spinning ? "Which wheel is spinning?" : "Hold RIGHT TRIGGER to spin it");
        telemetry.addLine("Y front left   B front right");
        telemetry.addLine("X back left    A back right");
        telemetry.addLine("D-pad down: nothing spins");
        telemetry.addLine("Spinning BACKWARD? Hold LEFT BUMPER while you press.");

        if (answered) {
            seen[step] = gamepad1.y ? 0 : gamepad1.b ? 1 : gamepad1.x ? 2 : gamepad1.a ? 3 : NOTHING;
            backward[step] = gamepad1.left_bumper;
            motors[step].setPower(0);
            step++;
        }
    }

    // What the answers mean.
    static String diagnose(int[] seen, boolean[] backward) {
        StringBuilder problems = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (seen[i] == NOTHING) {
                problems.append(MOTORS[i]).append(" doesn't spin: check its cable and set screw.\n");
                continue;
            }
            for (int j = 0; j < i; j++) {
                if (seen[j] == seen[i]) {
                    return "The same wheel was picked twice (" + CORNERS[seen[i]] + "). Press BACK and redo it.";
                }
            }
            if (seen[i] != i) {
                int j = seen[i];
                if (seen[j] == i) { // a clean swap of two motors: say it once
                    if (i < j) {
                        problems.append("SWAPPED: ").append(MOTORS[i]).append(" and ").append(MOTORS[j])
                                .append(". Swap their two motor cables at the hub, or their names in the config.\n");
                    }
                } else {
                    problems.append(MOTORS[i]).append(" is really the ").append(CORNERS[j])
                            .append(" wheel: fix its port in the config.\n");
                }
            }
            if (backward[i]) {
                problems.append("The ").append(CORNERS[seen[i]]).append(" wheel spins backward. ")
                        .append("Fix any swap first and test again. Still backward: check its power wires.\n");
            }
        }
        return problems.length() > 0 ? problems.toString()
                : "Motors are all right. Check the WHEELS: from above, the rollers must make an X. "
                + "If they do, try part 2.";
    }

    // ---------- Part 2 ----------

    private void testFloor() {
        double forward = gamepad1.dpad_up ? FLOOR_POWER : 0;
        double strafe = gamepad1.dpad_right ? FLOOR_POWER : gamepad1.dpad_left ? -FLOOR_POWER : 0;
        if (forward != 0) {
            strafe = 0;
        }
        // Same math as the teleop.
        motors[0].setPower(forward + strafe);
        motors[1].setPower(forward - strafe);
        motors[2].setPower(forward - strafe);
        motors[3].setPower(forward + strafe);

        String now = forward > 0 ? "FORWARD" : strafe > 0 ? "STRAFE RIGHT" : strafe < 0 ? "STRAFE LEFT" : "";
        if (odometry != null) {
            odometry.update();
            Pose p = odometry.pose();
            if (!now.equals(move)) {
                start = p;
            }
            if (!now.isEmpty() && start != null) {
                double dx = p.x() - start.x(), dy = p.y() - start.y();
                double cos = Math.cos(start.heading()), sin = Math.sin(start.heading());
                double ahead = dx * cos + dy * sin, left = -dx * sin + dy * cos;
                double turn = Math.toDegrees(Math.IEEEremainder(p.heading() - start.heading(), 2 * Math.PI));
                moved = String.format("%s: %.1f in %s, %.1f in %s, turned %.0f deg", now,
                        Math.abs(left), left >= 0 ? "LEFT" : "RIGHT",
                        Math.abs(ahead), ahead >= 0 ? "forward" : "back", turn);
            }
        }
        move = now;

        telemetry.addLine("RESULT");
        telemetry.addLine(diagnose(seen, backward));
        telemetry.addLine();
        telemetry.addLine("PART 2: ROBOT ON THE FLOOR, clear space.");
        telemetry.addLine("Hold D-pad left / right = strafe, up = forward.");
        telemetry.addData("Really moved", odometry == null ? "no Pinpoint found" : moved);
        telemetry.addLine("BACK = start over");
    }

    @Override
    public void stop() {
        for (DcMotor m : motors) {
            if (m != null) {
                m.setPower(0);
            }
        }
    }
}
