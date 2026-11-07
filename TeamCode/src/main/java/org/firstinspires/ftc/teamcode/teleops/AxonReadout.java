package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name = "Axon Readout")
public class AxonReadout extends OpMode {

    CRServo servoA, servoB;
    AnalogInput encA, encB;

    double lastA, lastB;     // last wrapped angle (0-360)
    double totalA, totalB;   // unwrapped total angle (degrees)

    double readAngle(AnalogInput enc) {
        return enc.getVoltage() / 3.3 * 360.0;
    }

    // returns the change in angle since last reading, handling the 360 -> 0 wrap
    double wrapDelta(double now, double last) {
        double d = now - last;
        if (d > 180) d -= 360;
        if (d < -180) d += 360;
        return d;
    }

    @Override
    public void init() {
        servoA = hardwareMap.get(CRServo.class, "axonA");
        servoB = hardwareMap.get(CRServo.class, "axonB");
        encA = hardwareMap.get(AnalogInput.class, "encA");
        encB = hardwareMap.get(AnalogInput.class, "encB");

        lastA = readAngle(encA);
        lastB = readAngle(encB);
    }

    @Override
    public void loop() {
        // manual control: left stick = A, right stick = B
        servoA.setPower(-gamepad1.left_stick_y);
        servoB.setPower(-gamepad1.right_stick_y);

        double angA = readAngle(encA);
        double angB = readAngle(encB);

        totalA += wrapDelta(angA, lastA);
        totalB += wrapDelta(angB, lastB);
        lastA = angA;
        lastB = angB;

        // press A to zero both at the current position
        if (gamepad1.a) {
            totalA = 0;
            totalB = 0;
        }

        telemetry.addLine("--- Axon A ---");
        telemetry.addData("Voltage", "%.3f", encA.getVoltage());
        telemetry.addData("Wrapped angle", "%.1f", angA);
        telemetry.addData("Total angle", "%.1f", totalA);
        telemetry.addData("Rotations", "%.2f", totalA / 360.0);

        telemetry.addLine("--- Axon B ---");
        telemetry.addData("Voltage", "%.3f", encB.getVoltage());
        telemetry.addData("Wrapped angle", "%.1f", angB);
        telemetry.addData("Total angle", "%.1f", totalB);
        telemetry.addData("Rotations", "%.2f", totalB / 360.0);

        telemetry.update();
    }
}