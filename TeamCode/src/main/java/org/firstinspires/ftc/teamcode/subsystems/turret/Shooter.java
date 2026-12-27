package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotSolver;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

import java.util.function.Supplier;

public class Shooter {
    private final DcMotorEx motor;
    private final Supplier<Pose> pose;

    private boolean enabled = false;
    private double trim = 0;
    private final ShotSolver solver;
    private double distOverride = Double.NaN;
    public void setDistanceOverride(double d) { distOverride = d; }
    public void clearDistanceOverride() { distOverride = Double.NaN; }

    private double target = 0;
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;

    private long inBandSinceNs = 0;   // when the flywheel entered the tolerance band

    public Shooter(HardwareMap hw, Supplier<Pose> pose, ShotSolver solver) {
        motor = hw.get(DcMotorEx.class, "shooter");
        this.pose = pose;
        this.solver = solver;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyPidf();
    }

    public void setEnabled(boolean on) {
        if (on && !enabled) {
            target = 0;          // not "at speed" until update() applies the real target
            inBandSinceNs = 0;
        }
        enabled = on;
    }
    public boolean isEnabled() { return enabled; }

    public void adjustTrim(double d) { trim += d; }
    public void setTrim(double t) { trim = t; }
    public void resetTrim() { trim = 0; }
    public double getTrim() { return trim; }

    public void update() {
        applyPidf();

        // The speed the flywheel would run at while shooting, right now
        double shootVelocity;
        if (ShooterConfig.manualMode) {
            shootVelocity = ShooterConfig.manualVelocity + trim;
        } else if (ShotSolver.enabled && solver.isValid()) {
            shootVelocity = solver.getFlywheel() + trim;
        } else {
            Pose p = pose.get();
            double[] z = TurretConfig.zone(p);
            double d = Double.isNaN(distOverride)
                    ? Math.hypot(z[0] - p.x(), z[1] - p.y())
                    : distOverride;
            shootVelocity = ShooterConfig.velocityFor(d) + z[3] + trim;
        }

        // Idle runs at IDLE_VELOCITY, or at the shooting speed if idleSameAsShoot is on
        double t = enabled ? shootVelocity : ShooterConfig.idleVelocityFor(shootVelocity);

        t = Math.max(ShooterConfig.MIN_VELOCITY, Math.min(ShooterConfig.MAX_VELOCITY, t));
        if (Math.abs(t - target) > 2) {
            target = t;
            motor.setVelocity(t);
        }

        // Track how long the flywheel has stayed inside the tolerance band
        boolean inBand = enabled && target > 0
                && Math.abs(target - motor.getVelocity()) <= ShooterConfig.velocityTolerance;
        if (inBand) {
            if (inBandSinceNs == 0) inBandSinceNs = System.nanoTime();
        } else {
            inBandSinceNs = 0;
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

    /** Spinning and near its target right now (used by the light). */
    public boolean isUpToSpeed() {
        return target > 0 && Math.abs(target - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }

    /** In the band continuously for at least ms milliseconds. */
    public boolean isStable(double ms) {
        return inBandSinceNs != 0 && (System.nanoTime() - inBandSinceNs) > ms * 1e6;
    }
    public void halt() {
        enabled = false;
        target = 0;
        inBandSinceNs = 0;
        motor.setVelocity(0);
        motor.setPower(0);
    }

    /** Enabled and stable at target (used by the shoot sequence). */
    public boolean atTargetVelocity() { return isStable(ShooterConfig.stableMs); }
}
