package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {

    private final DcMotor transfer;
    private final DcMotor transfer1;

    public Transfer(HardwareMap hardwareMap) {

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer1 = hardwareMap.get(DcMotor.class, "transfer1");
    }

    // Set any power from -1.0 to 1.0
    public void setPower(double power) {
        transfer.setPower(power);
        transfer1.setPower(power);

    }

    // Full speed forward
    public void forward() {
        transfer.setPower(1.0);
        transfer1.setPower(-1.0);


    }
    public void transfer0forward(){
        transfer.setPower(1.0);
    }
    public void transfer0reverse(){
        transfer.setPower(-1.0);
    }
    public void transfer1forward(){
        transfer1.setPower(1.0);
    }
    public void transfer1reverse(){
        transfer1.setPower(-1.0);
    }
    // Full speed reverse
    public void reverse() {
        transfer.setPower(-1.0);
        transfer1.setPower(1.0);
    }

    // Stop intake
    public void stop() {
        transfer.setPower(0);
        transfer1.setPower(0);
    }

}