package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class intakeServos {

    private final Servo servoStopper;
    private final Servo flowerArm;
    private final Servo light;

    public static double STOPPER_OPEN = 1.0;
    public static double STOPPER_CLOSED = 0.0;

    public static double FLOWER_ARM_OPEN = 0.53;
    public static double FLOWER_ARM_CLOSED = 1.0;

    // ---------------- Light colors (servo position = color) ----------------
    public static double LIGHT_OFF = 0.0;
    public static double LIGHT_RED = 0.3;
    public static double LIGHT_ORANGE = 0.333;
    public static double LIGHT_SAGE = 0.444;
    public static double LIGHT_GREEN = 0.5;
    public static double LIGHT_PURPLE = 0.722;
    public static double LIGHT_WHITE = 1.0;

    // ---------------- Light effect timing (ms) ----------------
    public static long IDLE_BREATH_MS = 2500;   // slow red <-> orange ember glow
    public static long PREP_SHIMMER_MS = 500;   // green shimmer while spinning up
    public static long FEED_SWEEP_MS = 450;     // rainbow sweep while feeding
    public static long REINIT_STROBE_MS = 80;   // purple/white strobe on pose reset

    private static final double LIGHT_WRITE_STEP = 0.004;   // ignore changes smaller than this

    // ---------------- State ----------------
    private boolean stopperOpen = false;
    private boolean flowerArmOpen = false;
    private double lastLightPos = -1;

    public intakeServos(HardwareMap hardwareMap) {
        servoStopper = hardwareMap.get(Servo.class, "servostopper");
        flowerArm = hardwareMap.get(Servo.class, "flowerarm");
        light = hardwareMap.get(Servo.class, "light");

        setStopperOpen(false);
        setFlowerArmOpen(false);
    }

    // ====================================================
    // Status light
    // ====================================================

    /**
     * Idle:      slow red/orange ember glow.
     * Prepping:  green shimmer.
     * Feeding:   fast rainbow sweep, red to purple and back.
     * Reinit:    purple/white strobe (overrides everything else).
     */
    public void updateLight(boolean shooting, boolean feeding, boolean reinit) {
        long t = System.currentTimeMillis();
        double pos;

        if (reinit) {
            pos = ((t / REINIT_STROBE_MS) % 2 == 0) ? LIGHT_PURPLE : LIGHT_WHITE;
        } else if (shooting && feeding) {
            pos = lerp(LIGHT_RED, LIGHT_PURPLE, triangle(t, FEED_SWEEP_MS));
        } else if (shooting) {
            pos = lerp(LIGHT_SAGE, LIGHT_GREEN, sine(t, PREP_SHIMMER_MS));
        } else {
            pos = lerp(LIGHT_RED, LIGHT_ORANGE, sine(t, IDLE_BREATH_MS));
        }

        writeLight(pos);
    }

    private void writeLight(double pos) {
        if (Math.abs(pos - lastLightPos) < LIGHT_WRITE_STEP) return;   // only write on real changes
        light.setPosition(pos);
        lastLightPos = pos;
    }

    /** Smooth 0..1..0 wave. */
    private static double sine(long t, long periodMs) {
        double phase = (t % periodMs) / (double) periodMs;
        return 0.5 + 0.5 * Math.sin(2 * Math.PI * phase);
    }

    /** Linear 0..1..0 ramp. */
    private static double triangle(long t, long periodMs) {
        double phase = (t % periodMs) / (double) periodMs;
        return phase < 0.5 ? phase * 2 : 2 - phase * 2;
    }

    private static double lerp(double a, double b, double f) {
        return a + f * (b - a);
    }

    // ====================================================
    // Stopper
    // ====================================================

    public void toggleStopper() { setStopperOpen(!stopperOpen); }

    public void setStopperOpen(boolean open) {
        stopperOpen = open;
        servoStopper.setPosition(open ? STOPPER_OPEN : STOPPER_CLOSED);
    }

    public boolean isStopperOpen() { return stopperOpen; }

    // ====================================================
    // Flower arm
    // ====================================================

    public void toggleFlowerArm() { setFlowerArmOpen(!flowerArmOpen); }

    public void setFlowerArmOpen(boolean open) {
        flowerArmOpen = open;
        flowerArm.setPosition(open ? FLOWER_ARM_OPEN : FLOWER_ARM_CLOSED);
    }

    public boolean isFlowerArmOpen() { return flowerArmOpen; }
}