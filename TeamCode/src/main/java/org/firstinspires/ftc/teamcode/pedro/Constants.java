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
        c.xPodOffset.set(-6.65);
        c.yPodOffset.set(-2.111);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // 3. Foresight Algorithm Configuration (Run ForesightTuner to populate PID & Feedforward gains)
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4384527126163283);
                Controller secondaryTranslationalForward = Controller.proportional(0.16199656163948156);
                Controller primaryTranslationalLateral = Controller.proportional(0.6112853185350015);
                Controller secondaryTranslationalLateral = Controller.proportional(0.225853591354147);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014485117079725753));
                c.brake.set(Controller.proportionalFeedforward(0.012312349517766889));

                c.headingFeedback.set(Controller.proportional(7.771762948758109));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0666109111189056, 0.0026986087933714657));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10472409701846246, 0.05412882824817729));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.922641615727331E-4, 0.0015389111340206364));

                c.maxAchievableForwardVelocity.set(70.29660194365721);
                c.maxAchievableStrafeVelocity.set(55.78514465237206);
                c.naturalForwardDeceleration.set(32.37579947001303);
                c.naturalStrafeDeceleration.set(78.93729766080853);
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
