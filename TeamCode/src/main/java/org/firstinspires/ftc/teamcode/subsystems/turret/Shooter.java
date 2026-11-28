package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

import java.util.function.Supplier;

public class Shooter {

    private final DcMotorEx shooter;
    private final Supplier<Pose> robotPose;

    private boolean enabled = false;
    private boolean targetApplied = false; // true once update() has set the real shooting target

    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;
    private double appliedTarget = Double.NaN;

    public Shooter(HardwareMap hardwareMap, Supplier<Pose> robotPose) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        this.robotPose = robotPose;

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyCoefficients();
    }

    public void setPower() {
        enabled = true;
        targetApplied = false;
    }

    public void stop() {
        enabled = false;
        targetApplied = false;
        // update() drops the target to IDLE_VELOCITY on the next loop
    }

    public void update() {
        applyCoefficients();

        double target;
        if (!enabled) {
            target = ShooterConfig.IDLE_VELOCITY;
        } else if (ShooterConfig.manualMode) {
            target = ShooterConfig.manualVelocity;
        } else {
            target = ShooterConfig.regression(robotPose.get());
        }

        target = Math.max(ShooterConfig.MIN_VELOCITY,
                Math.min(ShooterConfig.MAX_VELOCITY, target));

        if (target != appliedTarget) {
            appliedTarget = target;
            shooter.setVelocity(target);
        }

        if (enabled) targetApplied = true;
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
        return enabled && targetApplied
                && Math.abs(appliedTarget - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }

    public double getShooterVel() {
        return shooter.getVelocity();
    }

    public double getTargetVel() {
        return appliedTarget;
    }

    public boolean isEnabled() {
        return enabled;
    }
}