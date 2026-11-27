
package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.config.ShooterConfig.IDLE_VELOCITY;
import static org.firstinspires.ftc.teamcode.config.ShooterConfig.MAX_VELOCITY;
import static org.firstinspires.ftc.teamcode.config.ShooterConfig.MIN_VELOCITY;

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
    }

    public void stop() {
        enabled = false;
        // update() will drop the target to IDLE_VELOCITY on the next loop
    }

    public void update() {
        applyCoefficients();

        double target = enabled
                ? ShooterConfig.regression(robotPose.get())
                : IDLE_VELOCITY;

        target = Math.max(MIN_VELOCITY, Math.min(MAX_VELOCITY, target));

        if (target != appliedTarget) {
            appliedTarget = target;
            shooter.setVelocity(target);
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
        return enabled && Math.abs(appliedTarget - getShooterVel())
                <= ShooterConfig.velocityTolerance;
    }

    public double getShooterVel() {
        return shooter.getVelocity();
    }

    public double getTargetVel() {
        return enabled ? appliedTarget : 0;
    }

    public boolean isEnabled() {
        return enabled;
    }
}
