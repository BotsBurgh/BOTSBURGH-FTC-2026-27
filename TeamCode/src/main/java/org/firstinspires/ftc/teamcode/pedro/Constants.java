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
        c.xPodOffset.set(-6.685842);//-6.65   6.685842
        c.yPodOffset.set(-1.9677);//-2.11   1.9677
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // 3. Foresight Algorithm Configuration (Run ForesightTuner to populate PID & Feedforward gains)
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.37205235146736654);
                Controller secondaryTranslationalForward = Controller.proportional(0.13746340244526692);
                Controller primaryTranslationalLateral = Controller.proportional(0.5623153085908296);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2077604811825403);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013699122145973));
                c.brake.set(Controller.proportionalFeedforward(0.01164425382407705));

                c.headingFeedback.set(Controller.proportional(6.254409996749622));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05258347575208454, 0.005591465442209423));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1029481228016312, 0.060885341392653884));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011429234026925264, 0.0014283495812356516));

                c.maxAchievableForwardVelocity.set(74.88465971615774);
                c.maxAchievableStrafeVelocity.set(54.59808993725541);
                c.naturalForwardDeceleration.set(40.484921581930934);
                c.naturalStrafeDeceleration.set(76.00276684909991);
//                c.maxBrakingPower(.2);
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
