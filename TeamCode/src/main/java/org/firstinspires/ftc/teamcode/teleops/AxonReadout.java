package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Axon Readout", group = "Testing")
public class AxonReadout extends OpMode {

    private Servo aimer1;
    private Servo aimer2;

    private AnalogInput enc1;
    private AnalogInput enc2;

    private double masterPosition = 0.5;

    @Override
    public void init() {
        aimer1 = hardwareMap.get(Servo.class, "aimer1");
        aimer2 = hardwareMap.get(Servo.class, "aimer2");

        // Try getting enc1/enc2, fallback to aimer1/aimer2 for analog ports
        try {
            enc1 = hardwareMap.get(AnalogInput.class, "enc1");
        } catch (Exception e) {
            try {
                enc1 = hardwareMap.get(AnalogInput.class, "aimer1");
            } catch (Exception ex) {
                enc1 = null;
            }
        }

        try {
            enc2 = hardwareMap.get(AnalogInput.class, "enc2");
        } catch (Exception e) {
            try {
                enc2 = hardwareMap.get(AnalogInput.class, "aimer2");
            } catch (Exception ex) {
                enc2 = null;
            }
        }

//        aimer1.setPosition(masterPosition);
//        aimer2.setPosition(1.0 - masterPosition);
    }

    @Override
    public void loop() {
        // Single joystick control: gamepad1 left stick Y controls both servos in opposite directions
        double input = -gamepad1.left_stick_y;
        masterPosition += input * 0.005;

        // Clamp master position bounds between 0.0 and 1.0
        masterPosition = Math.max(0.0, Math.min(1.0, masterPosition));

        // Opposite direction positions for connected servos
        double pos1 = masterPosition;
        double pos2 = 1.0 - masterPosition;

        aimer1.setPosition(pos1);
        aimer2.setPosition(pos2);

        // Calculate Axon 12-bit ADC tick values (0 - 4095 ticks across 0 - 3.3V)
        double v1 = enc1 != null ? enc1.getVoltage() : 0.0;
        double v2 = enc2 != null ? enc2.getVoltage() : 0.0;

        int ticks1 = (int) Math.round((v1 / 3.3) * 4095.0);
        int ticks2 = (int) Math.round((v2 / 3.3) * 4095.0);

        telemetry.addData("Master Position", "%.3f", masterPosition);
        telemetry.addLine("--------------------");

        telemetry.addData("Aimer 1 Position", "%.3f", pos1);
        telemetry.addData("Aimer 1 Ticks", ticks1);
        telemetry.addData("Aimer 1 Voltage", "%.3f V", v1);

        telemetry.addLine("--------------------");

        telemetry.addData("Aimer 2 Position", "%.3f (OPPOSITE)", pos2);
        telemetry.addData("Aimer 2 Ticks", ticks2);
        telemetry.addData("Aimer 2 Voltage", "%.3f V", v2);

        telemetry.update();
    }
}
