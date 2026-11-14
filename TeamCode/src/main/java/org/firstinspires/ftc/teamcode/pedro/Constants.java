package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    // 1. Drivetrain Configuration (Run MecanumTuner to populate motor directions)
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // 2. Localizer Configuration (Run PinpointTuner to populate pod types, offsets, and directions)
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.8601029764010213);
        c.yPodOffset.set(-0.9076175539512333);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // 3. Foresight Algorithm Configuration (Run ForesightTuner to populate PID & Feedforward gains)
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3180703148638871);
                Controller secondaryTranslationalForward = Controller.proportional(0.1175184823468649);
                Controller primaryTranslationalLateral = Controller.proportional(0.44208381395899254);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16333815656078118);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013843167692417212));
                c.brake.set(Controller.proportionalFeedforward(0.01176669253855463));

                c.headingFeedback.set(Controller.proportional(5.9949717874440465));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06276052466332718, 0.004889414753818407));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07577485799624176, 0.05234060542627421));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001327486946963007, 0.0017261380429286948));

                c.maxAchievableForwardVelocity.set(73.45124142482356);
                c.maxAchievableStrafeVelocity.set(59.541842987613826);
                c.naturalForwardDeceleration.set(35.81214017480926);
                c.naturalStrafeDeceleration.set(70.04165494455636);
            }

    );

    /**
     * Constructs and returns the Pedro Pathing Follower instance.
     */
    public static Follower create(HardwareMap h) {
        Mecanum drivetrain = new Mecanum(h, drivetrainConfig);
        PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);
        return new Follower(localizer, drivetrain, new Foresight(foresightConfig));
    }
}
