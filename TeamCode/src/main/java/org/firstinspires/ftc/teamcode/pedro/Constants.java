package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/*
 * Pedro Pathing 3 robot constants.
 *
 * Each block below gets REPLACED by the code AutoTune generates (its "Java" tab) as you tune:
 *   1. drivetrainConfig  <- Mecanum Tuner
 *   2. localizerConfig   <- Pinpoint Tuner
 *   3. foresightConfig   <- Foresight Tuner
 * Tune in that order. AutoTune runs on the robot at http://192.168.43.1:10158
 */
public class Constants {

    /*
     * Drivetrain. Motor names match the teleop. The directions are the teleop's current ones;
     * the Mecanum Tuner checks each motor and generates the correct values.
     */
    /*
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        // Left front/back are swapped on purpose: on this robot "leftFrontDrive" is physically
        // the back-left wheel and vice versa (same fix as the teleop's strafe signs).
        c.frontLeftName.set("leftBackDrive");
        c.frontRightName.set("rightFrontDrive");
        c.backLeftName.set("leftFrontDrive");
        c.backRightName.set("rightBackDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    */


    /*
     * LM2 config turned around 180 deg so the INTAKE is the front (it had the shooter as the
     * front, but the autos, teleop and Limelight all use intake = front). Diagonal motors
     * swapped and every direction flipped. Was: FL rightBackDrive REV, FR leftBackDrive FWD,
     * BL rightFrontDrive REV, BR leftFrontDrive FWD.
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        // follower.manual() with 0 power brakes instead of coasting: the auto's tag aim stops with this.
        c.manualBrakeMode.set(true);
        c.frontLeftName.set("leftFrontDrive");
        c.frontRightName.set("rightFrontDrive");
        c.backLeftName.set("leftBackDrive");
        c.backRightName.set("rightBackDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    /*
     * goBILDA Pinpoint with 2 odometry pods. "pinpoint" must match its name in the robot config.
     * Pod type, directions and offsets are PLACEHOLDERS: the Pinpoint Tuner measures them.
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Turned around 180 deg with the drivetrain (intake = front): offsets negated and both
        // pod directions flipped. Was: x 4.0556, y 4.4731, X pod FORWARD, Y pod REVERSED.
        c.xPodOffset.set(-4.0555503424697035);
        c.yPodOffset.set(-4.473077969288263);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /*
     * Path-following tuning from the Foresight Tuner, 2026-12-23. After retuning, rescale the garden
     * speeds in PedroAutoLM1: they're a fraction of the top speed measured here.
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.44438738013942447);
                Controller secondaryTranslationalForward = Controller.proportional(0.16418926271202883);
                Controller primaryTranslationalLateral = Controller.proportional(0.875042656822388);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3233048801254576);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011410317131950247));
                c.brake.set(Controller.proportionalFeedforward(0.00969876956215771));

                c.headingFeedback.set(Controller.proportional(8.125272242148148));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05923713835788767, 0.010470620695508649));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0917384584076436, 0.09055832184968975));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002854028700059547, 0.0019926293660912173));

                c.maxAchievableForwardVelocity.set(69.09540974894887);
                c.maxAchievableStrafeVelocity.set(52.57557367911801);
                c.naturalForwardDeceleration.set(37.5518545454229);
                c.naturalStrafeDeceleration.set(55.42003664883722);
            }
    );

    // Builds the Pedro follower for this robot. Use this in autos: Constants.create(hardwareMap)
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
