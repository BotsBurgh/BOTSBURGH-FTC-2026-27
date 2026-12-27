package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "MechTest", group = "Test")
public class MechTest extends LinearOpMode {

    // Hardware config names. Change these to match your robot configuration.
    private static final String INTAKE_NAME    = "intake";
    private static final String TRANSFER0_NAME = "transfer";
    private static final String TRANSFER1_NAME = "transfer1";
    private static final String SHOOTER_NAME   = "shooter";
    private static double power = 0;

    @Override
    public void runOpMode() {
        DcMotor intake    = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        DcMotor transfer0 = hardwareMap.get(DcMotor.class, TRANSFER0_NAME);
        DcMotor shooter   = hardwareMap.get(DcMotor.class, SHOOTER_NAME);

        // Directions. transfer1 runs opposite transfer0 on your robot.
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer0.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{intake, transfer0, shooter}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        boolean intakeOn = false, transferOn = false, shooterOn = false;
        boolean lastA = false, lastB = false, lastX = false;

        telemetry.addLine("A = intake   B = transfer   X = shooter   Y = all off");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Toggle on button press
            if (gamepad1.a && !lastA) intakeOn   = !intakeOn;
            if (gamepad1.b && !lastB) transferOn = !transferOn;
            if (gamepad1.x && !lastX) shooterOn  = !shooterOn;
            if (gamepad1.y) { intakeOn = false; transferOn = false; shooterOn = false; }
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastX = gamepad1.x;

            intake.setPower(intakeOn ? 1.0 : 0.0);
            transfer0.setPower(transferOn ? 1.0 : 0.0);
            shooter.setPower(shooterOn ? 1.0 : 0.0);

            telemetry.addData("Intake (A)", intakeOn ? "ON" : "off");
            telemetry.addData("Transfer (B)", transferOn ? "ON" : "off");
            telemetry.addData("Shooter (X)", shooterOn ? "ON" : "off");
            telemetry.update();
        }

        intake.setPower(0);
        transfer0.setPower(0);
        shooter.setPower(0);
    }
}