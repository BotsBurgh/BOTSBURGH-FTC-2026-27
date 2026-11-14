package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {

    private DcMotorEx shooter;


    public Shooter(HardwareMap hardwareMap) {

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setPower() {

        shooter.setPower(ShooterConfig.speed);

    }

    public void stop() {
        shooter.setPower(0);
    }

    public double getShooterVel() {
        return shooter.getVelocity();
    }

}