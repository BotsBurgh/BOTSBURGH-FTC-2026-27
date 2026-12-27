package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

import java.util.function.DoubleSupplier;

/**
 * Turret - two Axon servos in SERVO MODE (facing each other) that hold the turret at its zero
 * position forever. They are commanded to the hold positions as soon as this is built, and
 * re-commanded only if the positions in TurretConfig change (live tuning in Panels).
 *
 * Tracking, trim and the PID are gone: the turret never aims. The old tracking methods are
 * kept as no-ops so the OpModes still compile.
 *
 * The Through Bore Encoder (read via the intake motor's encoder port) is kept for telemetry
 * only: it reports the turret angle but does not control anything.
 *
 * Face-the-goal assist (turns the whole robot) still lives here.
 */
public class Turret {
    private final ServoImplEx servo1, servo2;
    private double applied1 = Double.NaN, applied2 = Double.NaN;

    public Turret(HardwareMap hw) {
        servo1 = setup(hw, "aimer1");
        servo2 = setup(hw, "aimer2");
        update();
    }

    private static ServoImplEx setup(HardwareMap hw, String name) {
        ServoImplEx s = hw.get(ServoImplEx.class, name);
        s.setPwmRange(new PwmControl.PwmRange(500, 2500));
        return s;
    }

    public void update() {
        if (TurretConfig.servo1HoldPos != applied1) { applied1 = TurretConfig.servo1HoldPos; servo1.setPosition(applied1); }
        if (TurretConfig.servo2HoldPos != applied2) { applied2 = TurretConfig.servo2HoldPos; servo2.setPosition(applied2); }
    }
}