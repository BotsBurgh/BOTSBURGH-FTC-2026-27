package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "shootingthetestinger", group = "Test")
public class ShooterTest extends LinearOpMode {

    // change this if needed
    private static final String SHOOTER_1_NAME = "shooter1";
    private static final String SHOOTER_2_NAME = "shooter2";

    @Override
    public void runOpMode() {
        DcMotor shooter1 = hardwareMap.get(DcMotor.class, SHOOTER_1_NAME);
        DcMotor shooter2 = hardwareMap.get(DcMotor.class, SHOOTER_2_NAME);

        // The two flywheel motors face opposite ways
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{shooter1, shooter2}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        boolean shooterOn = false;
        boolean lastX = false;

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.x && !lastX) shooterOn = !shooterOn;
            lastX = gamepad1.x;

            double power = shooterOn ? 1.0 : 0.0;
            shooter1.setPower(power);
            shooter2.setPower(power);

            telemetry.addData("Shooter (X)", shooterOn ? "ON" : "off");
            telemetry.update();
        }

        shooter1.setPower(0);
        shooter2.setPower(0);
    }
}