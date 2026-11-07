package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;

@TeleOp(name = "NewRoboTeleop", group = "TeleOp")
public class NewRoboTeleop  extends OpMode {

    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;

    private boolean shooterActive = false;
    private boolean lastA = false;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Transfer Controls
        if (gamepad1.left_bumper) {
            transfer.forward();
        } else if (gamepad1.left_trigger > 0.1) {
            transfer.reverse();
        } else {
            transfer.stop();
        }

        // Intake Controls
        if (gamepad1.right_bumper) {
            intake.forward();
        } else if (gamepad1.right_trigger > 0.1) {
            intake.reverse();
        } else {
            intake.stop();
        }

        // Shooter Toggle on Gamepad 1 'A' Button Press
        if (gamepad1.a && !lastA) {
            shooterActive = !shooterActive;
        }
        lastA = gamepad1.a;

        if (shooterActive) {
            shooter.setPower();
        } else {
            shooter.stop();
        }

        telemetry.addData("Shooter Status", shooterActive ? "ACTIVE" : "STOPPED");
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
    }
}
