package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "TunerTesting", group = "Tuning")
public class TunerTestingTelOp extends OpMode {

    private DcMotorEx turret;
    private TelemetryManager panels;

    private double targetPower = 0.0;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;

    @Override
    public void init() {
        // Initialize the turret motor from hardwareMap
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Initialize Panels FTC telemetry
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Button A press toggle (-0.60 power)
        if (gamepad1.a && !lastA) {
            if (targetPower == -0.6) {
                targetPower = 0.0; // Pressing A again stops it
            } else {
                targetPower = -0.6;
            }
        }
        lastA = gamepad1.a;

        // Button B press toggle (-0.65 power)
        if (gamepad1.b && !lastB) {
            if (targetPower == -0.65) {
                targetPower = 0.0; // Pressing B again stops it
            } else {
                targetPower = -0.65;
            }
        }
        lastB = gamepad1.b;

        // Button X press to stop motor
        if (gamepad1.x && !lastX) {
            targetPower = 0.0;
        }
        lastX = gamepad1.x;

        // Set power to turret motor
        turret.setPower(targetPower);

        // Send telemetry data to Panels FTC
        panels.debug("Turret Target Power", targetPower);
        panels.debug("Turret Position", turret.getCurrentPosition());
        panels.debug("Turret Velocity", turret.getVelocity());
        panels.debug("Controls", "Press A: -0.60 | Press B: -0.65 | Press X: Stop");
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        turret.setPower(0);
    }
}
