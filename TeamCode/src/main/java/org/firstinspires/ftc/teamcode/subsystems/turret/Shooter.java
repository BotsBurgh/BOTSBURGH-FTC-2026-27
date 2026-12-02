package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class Shooter {
    private final MovingShot shot = new MovingShot();
    private final DoubleSupplier velX, velY, omega;
    private final DcMotorEx shooter;
    private final Supplier<Pose> robotPose;

    private boolean enabled = false;
    private boolean targetApplied = false; // true once update() has set the real shooting target

    private double velocityTrim = 0;       // ticks/s added to the computed target

    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;
    private double appliedTarget = Double.NaN;

    public Shooter(HardwareMap hardwareMap, Supplier<Pose> robotPose,
                   DoubleSupplier velX, DoubleSupplier velY, DoubleSupplier omega) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        this.robotPose = robotPose;
        this.velX = velX;
        this.velY = velY;
        this.omega = omega;

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyCoefficients();
    }

    // ---------------- Enable / disable ----------------

    public void setPower() {
        enabled = true;
        targetApplied = false;
    }

    public void stop() {
        enabled = false;
        targetApplied = false;
        // update() keeps the flywheel at shot speed (idleAtShotSpeed) or IDLE_VELOCITY
    }

    // ---------------- Trim ----------------

    public void adjustTrim(double delta) { velocityTrim += delta; }
    public void setTrim(double trim)     { velocityTrim = trim; }
    public void resetTrim()              { velocityTrim = 0; }
    public double getTrim()              { return velocityTrim; }

    // ---------------- Update ----------------

    public void update() {
        applyCoefficients();

        double target;
        if (enabled && ShooterConfig.manualMode) {
            target = ShooterConfig.manualVelocity;
        } else if (enabled || ShooterConfig.idleAtShotSpeed) {
            // Same target whether shooting or idling, so the flywheel is always at shot speed
            Pose p = robotPose.get();
            shot.update(p.x(), p.y(), p.heading(),
                    velX.getAsDouble(), velY.getAsDouble(), omega.getAsDouble());
            target = (ShooterConfig.sotmEnabled && shot.isValid())
                    ? shot.getVelocity()
                    : ShooterConfig.regression(p);
        } else {
            target = ShooterConfig.IDLE_VELOCITY;
        }

        // Trim only affects shot speeds, not the fixed idle speed
        if (enabled || ShooterConfig.idleAtShotSpeed) target += velocityTrim;

        target = Math.max(ShooterConfig.MIN_VELOCITY,
                Math.min(ShooterConfig.MAX_VELOCITY, target));

        if (Double.isNaN(appliedTarget) || Math.abs(target - appliedTarget) > 5) {
            appliedTarget = target;
            shooter.setVelocity(target);
        }

        if (enabled) targetApplied = true;
    }

    // ---------------- Aim ----------------

    /** Radians to turn (+ = CCW) to point at the goal. Uses the moving-shot angle when SOTM is on. */
    public double getAimError(Pose p, double aimOffsetRad) {
        double angle;
        if (ShooterConfig.sotmEnabled && shot.isValid()) {
            angle = shot.getFieldAngle();
        } else {
            double[] g = ShooterConfig.goalFor(p.x());
            angle = Math.atan2(g[1] - p.y(), g[0] - p.x());
        }
        double err = angle - p.heading() - aimOffsetRad;
        return Math.atan2(Math.sin(err), Math.cos(err));   // wrap to [-pi, pi]
    }

    public MovingShot getShot() {
        return shot;
    }

    // ---------------- PIDF ----------------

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

    // ---------------- Getters ----------------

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
    public boolean isUpToSpeed() {
        return !Double.isNaN(appliedTarget)
                && Math.abs(appliedTarget - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }
}