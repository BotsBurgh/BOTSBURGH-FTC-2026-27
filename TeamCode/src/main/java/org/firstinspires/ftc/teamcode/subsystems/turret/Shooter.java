package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {

    private DcMotorEx flywheel1;
    private DcMotorEx flywheel2;

    public Shooter(HardwareMap hardwareMap) {

        flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void update() {

        if (ShooterConfig.ENABLED) {
            flywheel1.setVelocity(ShooterConfig.FLYWHEEL_1_VELOCITY);
            flywheel2.setVelocity(ShooterConfig.FLYWHEEL_2_VELOCITY);
        } else {
            stop();
        }
    }

    public void stop() {
        flywheel1.setPower(0);
        flywheel2.setPower(0);
    }

    public double getVelocity1() {
        return flywheel1.getVelocity();
    }

    public double getVelocity2() {
        return flywheel2.getVelocity();
    }
}