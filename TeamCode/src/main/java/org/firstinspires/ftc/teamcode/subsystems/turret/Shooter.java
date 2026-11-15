package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {

    private final DcMotorEx shooter;

    private boolean enabled = false;

    // Last values sent to the hub, so we only write when something changes
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;
    private double appliedTarget = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyCoefficients();
    }

    /** Spin up to the configured target. Call update() every loop. */
    public void setPower() {
        enabled = true;
    }

    public void stop() {
        enabled = false;
        appliedTarget = Double.NaN;
        shooter.setVelocity(0);
        shooter.setPower(0);
    }

    /** Run once per loop: pushes live config changes to the motor controller. */
    public void update() {
        applyCoefficients();

        if (enabled && ShooterConfig.targetVelocity != appliedTarget) {
            appliedTarget = ShooterConfig.targetVelocity;
            shooter.setVelocity(appliedTarget);
        }
    }

    private void applyCoefficients() {
        if (ShooterConfig.kP != appliedP || ShooterConfig.kI != appliedI
                || ShooterConfig.kD != appliedD || ShooterConfig.kF != appliedF) {
            appliedP = ShooterConfig.kP;
            appliedI = ShooterConfig.kI;
            appliedD = ShooterConfig.kD;
            appliedF = ShooterConfig.kF;
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(appliedP, appliedI, appliedD, appliedF));
        }
    }

    public boolean atTargetVelocity() {
        return enabled && Math.abs(ShooterConfig.targetVelocity - getShooterVel())
                <= ShooterConfig.velocityTolerance;
    }

    public double getShooterVel() {
        return shooter.getVelocity();
    }

    public double getTargetVel() {
        return enabled ? ShooterConfig.targetVelocity : 0;
    }

    public boolean isEnabled() {
        return enabled;
    }
}