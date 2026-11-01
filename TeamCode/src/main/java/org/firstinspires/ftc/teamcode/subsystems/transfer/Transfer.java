package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {

    private final DcMotor transfer;

    public Transfer(HardwareMap hardwareMap) {

        transfer = hardwareMap.get(DcMotor.class, "transfer");
    }

    // Set any power from -1.0 to 1.0
    public void setPower(double power) {
        transfer.setPower(power);
    }

    // Full speed forward
    public void forward() {
        transfer.setPower(1.0);
    }

    // Full speed reverse
    public void reverse() {
        transfer.setPower(-1.0);
    }

    // Stop intake
    public void stop() {
        transfer.setPower(0);
    }
}