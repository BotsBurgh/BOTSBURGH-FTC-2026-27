package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class Shooter {
    private final DcMotorEx[] motors;      // both flywheel motors, always commanded together
    private final DcMotorEx lead;          // velocity is read from this one
    private final VoltageSensor battery;

    private boolean enabled = false;
    private double requested = 0;          // what the calculator asked for
    private double trim = 0;               // per-shot offset (autos use this)
    public double velocityOffset = 0;      // live offset
    private double target = 0;             // what the motors are actually commanded
    private long inBandSinceNs = 0;

    private double voltage = 12.0;
    private long lastVoltageNs = 0;
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;

    public Shooter(HardwareMap hw) {
        lead = hw.get(DcMotorEx.class, "shooterL");
        DcMotorEx right = hw.get(DcMotorEx.class, "shooterR");
        motors = new DcMotorEx[]{lead, right};
        // If the two motors face opposite ways, reverse one: right.setDirection(DcMotor.Direction.REVERSE);
        right.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotorEx m : motors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        battery = hw.voltageSensor.iterator().next();
    }

    // ---------------- Commands ----------------

    public void setTarget(double ticksPerSec) { requested = ticksPerSec; }

    public void setEnabled(boolean on) {
        if (on && !enabled) { target = 0; inBandSinceNs = 0; }   // not "at speed" until update() applies it
        enabled = on;
    }
    public boolean isEnabled() { return enabled; }

    public void adjustTrim(double d) { trim += d; }
    public void setTrim(double t) { trim = t; }
    public void resetTrim() { trim = 0; }
    public double getTrim() { return trim; }

    // ---------------- Loop ----------------

    public void update() {
        updateVoltage();

        double shoot = requested + trim + velocityOffset;
        double t = enabled ? shoot : ShooterConfig.idleVelocityFor(shoot);
        if (t > 0) t = Math.max(ShooterConfig.MIN_VELOCITY, Math.min(ShooterConfig.MAX_VELOCITY, t));
        target = t;

        setPower(controller.calculate(lead.getVelocity(), target, voltage));

        boolean inBand = enabled && target > 0 && isUpToSpeed();
        if (!inBand) inBandSinceNs = 0;
        else if (inBandSinceNs == 0) inBandSinceNs = System.nanoTime();
    }

    public void halt() {
        enabled = false;
        target = 0;
        inBandSinceNs = 0;
        for (DcMotorEx m : motors) {
            m.setVelocity(0);
            m.setPower(0);
        }
    }

    /** writes pidf to the motors, only pushes if something changed **/
    private final FlywheelController controller = new FlywheelController();
    private double lastPower = -1;

    private void updateVoltage() {
        long now = System.nanoTime();
        if (now - lastVoltageNs > 250_000_000L) {
            lastVoltageNs = now;
            voltage = battery.getVoltage();
        }
    }

    private void setPower(double p) {
        if (Math.abs(p - lastPower) < 0.005) return;      // only write when it changed
        for (DcMotorEx m : motors) m.setPower(p);
        lastPower = p;
    }

    // ---------------- Status ----------------

    public double getShooterVel() { return lead.getVelocity(); }
    public double getTargetVel() { return target; }
    public double getVoltage() { return voltage; }
    public double getPower() { return lastPower; }
    public boolean isUpToSpeed() {
        return target > 0 && Math.abs(target - getShooterVel()) <= ShooterConfig.velocityTolerance;
    }
    public boolean isStable(double ms) {
        return inBandSinceNs != 0 && (System.nanoTime() - inBandSinceNs) > ms * 1e6;
    }
    public boolean atTargetVelocity() { return isStable(ShooterConfig.stableMs); }
}