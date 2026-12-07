package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class intakeServos {

    private final Servo servoStopper;
    private final Servo nectarBlocker;
    private final Servo flowerArm;

    // Axon Servo Positions (Limits)
    public static double STOPPER_OPEN = 1.0;
    public static double STOPPER_CLOSED = 0.0;

    public static double NECTAR_BLOCKER_CLOSED = 1.0;
    public static double NECTAR_BLOCKER_OPEN = 0.35;
    public static double NECTAR_BLOCKER_AUTO = 0.1;

    public static double FLOWER_ARM_OPEN = 0.53;
    public static double FLOWER_ARM_CLOSED =1.0;

    private boolean stopperOpen = false;
    private boolean nectarBlockerOpen = false;
    private boolean flowerArmOpen = false;
    private final Servo light;

    // Light positions (goBILDA RGB indicator). Verify on your hardware.
    public static double LIGHT_RED = .3;
    public static double LIGHT_GREEN = 0.5;
    public static double LIGHT_PURPLE = 0.722;
    public static double LIGHT_OFF = 0.0;
    public static long PULSE_PERIOD_MS = 300;   // full on/off cycle while shooting

    private double lastLightPos = -1;

    // Current commanded nectar blocker position (kept in sync by the toggle and the nudge)
    private double nectarPos = NECTAR_BLOCKER_CLOSED;

    public intakeServos(HardwareMap hardwareMap) {
        servoStopper = hardwareMap.get(Servo.class, "servostopper");
        nectarBlocker = hardwareMap.get(Servo.class, "nectarblocker");
        flowerArm = hardwareMap.get(Servo.class, "flowerarm");
        light = hardwareMap.get(Servo.class, "light");   // change to your config name

        // Set initial positions
        setStopperOpen(false);
        setNectarBlockerOpen(false);
        setFlowerArmOpen(false);
    }

    public void toggleStopper() {
        setStopperOpen(!stopperOpen);
    }

    public void setStopperOpen(boolean open) {
        stopperOpen = open;
        if (servoStopper != null) {

            servoStopper.setPosition(stopperOpen ? STOPPER_OPEN : STOPPER_CLOSED);
        }
    }
    /** Purple pulse while shooting, otherwise red until up to speed, then green. */
    /**
     * Feeding: flash red/green. Shoot sequence (spinning up/aiming): solid red.
     * Transfer running: solid green. Otherwise: off.
     */
    public static long SHOOT_CYCLE_MS = 100;    // time on each color while feeding
    public static long REINIT_FLASH_MS = 150;   // purple/red half period

    /**
     * Idle: red. Prepping to shoot: green. Feeding: fast purple/green/red cycle.
     * Reinit (pose reset): flashing purple. transferOn is unused, kept so callers still compile.
     */
    public void updateLight(boolean shooting, boolean feeding, boolean transferOn, boolean reinit) {
        if (light == null) return;

        long t = System.currentTimeMillis();
        double pos;

        if (shooting && feeding) {
            int phase = (int) ((t / SHOOT_CYCLE_MS) % 3);
            pos = phase == 0 ? LIGHT_PURPLE : (phase == 1 ? LIGHT_GREEN : LIGHT_RED);
        } else if (shooting) {
            pos = LIGHT_GREEN;
        } else if (reinit) {
            pos = ((t / REINIT_FLASH_MS) % 2 == 0) ? LIGHT_PURPLE : LIGHT_RED;
        } else {
            pos = LIGHT_RED;
        }

        if (pos != lastLightPos) {   // only write when it changes
            light.setPosition(pos);
            lastLightPos = pos;
        }
    }

    public void toggleNectarBlocker() {
        setNectarBlockerOpen(!nectarBlockerOpen);
    }


    public void setNectarBlockerOpen(boolean open) {
        nectarBlockerOpen = open;
        nectarPos = nectarBlockerOpen ? NECTAR_BLOCKER_OPEN : NECTAR_BLOCKER_CLOSED;
        if (nectarBlocker != null) {
            nectarBlocker.setPosition(nectarPos);
        }
    }
    public void setNectarBlockerPos(double pos) {
        nectarPos = Math.max(0.0, Math.min(1.0, pos));
        if (nectarBlocker != null) nectarBlocker.setPosition(nectarPos);
        nectarBlockerOpen = Math.abs(nectarPos - NECTAR_BLOCKER_OPEN)
                < Math.abs(nectarPos - NECTAR_BLOCKER_CLOSED);
    }

    public void setNectarBlockerAuto() {
        setNectarBlockerPos(NECTAR_BLOCKER_AUTO);
    }
    /**
     * Move the nectar blocker by delta (position units), clamped between its closed and open
     * limits. Used for fine adjustment from driver 2.
     */
    public void nudgeNectarBlocker(double delta) {
        double lo = Math.min(NECTAR_BLOCKER_AUTO, Math.min(NECTAR_BLOCKER_OPEN, NECTAR_BLOCKER_CLOSED));
        double hi = Math.max(NECTAR_BLOCKER_OPEN, NECTAR_BLOCKER_CLOSED);
        nectarPos = Math.max(lo, Math.min(hi, nectarPos + delta));

        if (nectarBlocker != null) {
            nectarBlocker.setPosition(nectarPos);
        }

        // Keep the open/closed flag meaningful: whichever limit it's nearer to
        nectarBlockerOpen = Math.abs(nectarPos - NECTAR_BLOCKER_OPEN)
                < Math.abs(nectarPos - NECTAR_BLOCKER_CLOSED);
    }

    public double getNectarBlockerPos() {
        return nectarPos;
    }

    public void toggleFlowerArm() {
        setFlowerArmOpen(!flowerArmOpen);
    }

    public void setFlowerArmOpen(boolean open) {
        flowerArmOpen = open;
        if (flowerArm != null) {
            flowerArm.setPosition(flowerArmOpen ? FLOWER_ARM_OPEN : FLOWER_ARM_CLOSED);
        }
    }

    public boolean isStopperOpen() {
        return stopperOpen;
    }

    public boolean isNectarBlockerOpen() {
        return nectarBlockerOpen;
    }

    public boolean isFlowerArmOpen() {
        return flowerArmOpen;
    }
}
