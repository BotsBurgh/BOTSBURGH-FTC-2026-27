package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Axon Readout - two Axon MK2 Max servos mounted facing each other and linked.
 * Both run in servo mode, limited to LIMIT_DEG of travel from their start position.
 * Servo 2 is mirrored so the pair moves as one mechanism.
 *
 * Controls (gamepad1): Left Stick Y moves the pair.
 */
@TeleOp(name = "Axon Readout", group = "Testing")
public class AxonReadout extends OpMode {

    // Axon in servo mode spans ~355 deg at 500-2500 us; adjust if your measured range differs
    private static final double FULL_RANGE_DEG = 355.0;
    private static final double LIMIT_DEG = 180.0;
    private static final int PWM_MIN_US = 500;
    private static final int PWM_MAX_US = 2500;

    // Axon analog feedback is 0..3.3 V over a full 360 deg
    private static final double ANALOG_RANGE_DEG = 360.0;

    private static final double SPEED = 0.005; // position change per loop at full stick

    private ServoImplEx aimer1, aimer2;
    private AnalogInput enc1, enc2;

    // 0..1 across the limited LIMIT_DEG range
    private double master = 0.0;

    // Analog angle at start, so we can show travel relative to start
    private double start1Deg, start2Deg;

    @Override
    public void init() {
        aimer1 = setupServo("aimer1");
        aimer2 = setupServo("aimer2");

        enc1 = hardwareMap.tryGet(AnalogInput.class, "enc1");
        enc2 = hardwareMap.tryGet(AnalogInput.class, "enc2");

        telemetry.addData("Encoder 1", enc1 != null ? "found" : "MISSING (enc1)");
        telemetry.addData("Encoder 2", enc2 != null ? "found" : "MISSING (enc2)");
        telemetry.update();
    }

    @Override
    public void start() {
        start1Deg = readDegrees(enc1);
        start2Deg = readDegrees(enc2);
        applyPositions();
    }

    @Override
    public void loop() {
        master += -gamepad1.left_stick_y * SPEED;
        master = Math.max(0.0, Math.min(1.0, master));
        applyPositions();

        double angle1 = readDegrees(enc1);
        double angle2 = readDegrees(enc2);

        telemetry.addData("Command", "%.3f  (%.1f deg of %.0f)", master, master * LIMIT_DEG, LIMIT_DEG);
        telemetry.addLine();
        addServoTelemetry("Axon 1", enc1, angle1, start1Deg);
        telemetry.addLine();
        addServoTelemetry("Axon 2", enc2, angle2, start2Deg);
        telemetry.update();
    }

    // ---------------- Helpers ----------------

    private ServoImplEx setupServo(String name) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, name);
        servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        // Limit travel to LIMIT_DEG: setPosition(0..1) now maps onto the first 180 deg
        servo.scaleRange(0.0, LIMIT_DEG / FULL_RANGE_DEG);
        return servo;
    }

    private void applyPositions() {
        aimer1.setPosition(master);
        aimer2.setPosition(1.0 - master); // mirrored: faces the other way
    }

    private double readDegrees(AnalogInput enc) {
        if (enc == null) return 0;
        return enc.getVoltage() / enc.getMaxVoltage() * ANALOG_RANGE_DEG;
    }

    private void addServoTelemetry(String label, AnalogInput enc, double angle, double startAngle) {
        if (enc == null) {
            telemetry.addData(label, "no encoder");
            return;
        }
        // Signed travel since start, wrapped to -180..180
        double delta = ((angle - startAngle + 540) % 360) - 180;

        telemetry.addData(label + " Voltage", "%.3f V", enc.getVoltage());
        telemetry.addData(label + " Ticks", "%d / 4095",
                Math.round(enc.getVoltage() / enc.getMaxVoltage() * 4095.0));
        telemetry.addData(label + " Angle", "%.1f deg", angle);
        telemetry.addData(label + " From Start", "%+.1f deg", delta);
    }
}