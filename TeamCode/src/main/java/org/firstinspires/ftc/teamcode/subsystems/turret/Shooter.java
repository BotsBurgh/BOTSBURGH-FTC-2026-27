package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class Shooter {
    private final DcMotorEx motor;
    private final Supplier<Pose> pose;

    private boolean enabled = false;
    private double trim = 0;
    private double target = 0;
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;

    public Shooter(HardwareMap hw, Supplier<Pose> pose) {
        motor = hw.get(DcMotorEx.class, "shooter");
        this.pose = pose;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyPidf();
    }

    public void setEnabled(boolean on) {
        if (on && !enabled) target = 0;   // not "at speed" until update() applies the real target
        enabled = on;
    }
    public boolean isEnabled() { return enabled; }

    public void adjustTrim(double d) { trim += d; }
    public void setTrim(double t) { trim = t; }
    public void resetTrim() { trim = 0; }
    public double getTrim() { return trim; }

    public void update() {
        applyPidf();

        double t;
        if (!enabled) {
            t = ShooterConfig.IDLE_VELOCITY;                       // no pose lookup
        } else if (ShooterConfig.manualMode) {
            t = ShooterConfig.manualVelocity + trim;
        } else {
            Pose p = pose.get();
            double[] z = TurretConfig.zone(p);
            double d = Math.hypot(z[0] - p.x(), z[1] - p.y());
            t = ShooterConfig.velocityFor(d) + z[3] + trim;
        }

        t = Math.max(ShooterConfig.MIN_VELOCITY, Math.min(ShooterConfig.MAX_VELOCITY, t));
        if (Math.abs(t - target) > 2) {
            target = t;
            motor.setVelocity(t);
        }
    }

    private void applyPidf() {
        if (ShooterConfig.kP != appliedP || ShooterConfig.kI != appliedI
                || ShooterConfig.kD != appliedD || ShooterConfig.kF != appliedF) {
            appliedP = ShooterConfig.kP; appliedI = ShooterConfig.kI;
            appliedD = ShooterConfig.kD; appliedF = ShooterConfig.kF;
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(appliedP, appliedI, appliedD, appliedF));
        }
    }

    public double getShooterVel() { return motor.getVelocity(); }
    public double getTargetVel() { return target; }

    /** Spinning and near its target (used by the light). */
    public boolean isUpToSpeed() {
        return target > 0 && Math.abs(target - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }

    /** Same, but only counts when the shooter is switched on (used by the shoot sequence). */
    public boolean atTargetVelocity() { return enabled && isUpToSpeed(); }
}