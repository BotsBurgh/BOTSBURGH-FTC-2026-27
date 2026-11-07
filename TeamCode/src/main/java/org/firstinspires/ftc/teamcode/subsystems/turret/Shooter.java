package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {

    private DcMotorEx outtakeL;
    private DcMotorEx outtakeR;

    public double speed = 1.0;

    public Shooter(HardwareMap hardwareMap) {

        outtakeL = hardwareMap.get(DcMotorEx.class, "outtakeL");
        outtakeR = hardwareMap.get(DcMotorEx.class, "outtakeR");

        outtakeL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        outtakeL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setPower() {

        outtakeL.setPower(speed);
        outtakeR.setPower(-speed);

    }

    public void stop() {
        outtakeL.setPower(0);
        outtakeR.setPower(0);
    }

    public double getVelocity1() {
        return outtakeL.getVelocity();
    }

    public double getVelocity2() {
        return outtakeR.getVelocity();
    }
}