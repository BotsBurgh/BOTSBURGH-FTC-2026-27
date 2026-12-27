package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Configurable
public class Transfer {


    private final DcMotor transfer;


    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    }


    public void setPower(double power) {
        transfer.setPower(power);

    }

    public void forward() {
        transfer.setPower(1.0);

    }

    public void reverse() {
        transfer.setPower(-1.0);

    }

    public void transfer0forward() { transfer.setPower(1.0); }
    public void transfer0reverse() { transfer.setPower(-1.0); }


    public void stop() {
        transfer.setPower(0);
    }

    // Stop one motor without touching the other
    public void stop0() { transfer.setPower(0); }

    // ---------------- Telemetry ----------------

    public double getVel1() { return transfer.getPower(); }
}