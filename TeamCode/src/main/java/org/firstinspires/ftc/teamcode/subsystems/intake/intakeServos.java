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
    public static double NECTAR_BLOCKER_OPEN = 0.4;

    public static double FLOWER_ARM_OPEN = 0.53;
    public static double FLOWER_ARM_CLOSED =1.0;

    private boolean stopperOpen = false;
    private boolean nectarBlockerOpen = false;
    private boolean flowerArmOpen = false;

    // Current commanded nectar blocker position (kept in sync by the toggle and the nudge)
    private double nectarPos = NECTAR_BLOCKER_CLOSED;

    public intakeServos(HardwareMap hardwareMap) {
        servoStopper = hardwareMap.get(Servo.class, "servostopper");
        nectarBlocker = hardwareMap.get(Servo.class, "nectarblocker");
        flowerArm = hardwareMap.get(Servo.class, "flowerarm");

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

    /**
     * Move the nectar blocker by delta (position units), clamped between its closed and open
     * limits. Used for fine adjustment from driver 2.
     */
    public void nudgeNectarBlocker(double delta) {
        double lo = Math.min(NECTAR_BLOCKER_OPEN, NECTAR_BLOCKER_CLOSED);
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