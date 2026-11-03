package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;

@TeleOp(name = "NewRoboTeleop", group = "TeleOp")
public class IntakeTransferTeleOp extends OpMode {

    private Intake intake;
    private Transfer transfer;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
    }

    @Override
    public void loop() {
        // A = Transfer
        transfer.setPower(gamepad1.a ? 0.2 : 0.0);

        // Left Trigger = Intake
        intake.setPower(gamepad1.left_trigger);
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
    }
}