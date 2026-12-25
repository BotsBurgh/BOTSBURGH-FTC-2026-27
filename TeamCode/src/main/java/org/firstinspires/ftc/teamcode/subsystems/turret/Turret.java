package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

import java.util.function.DoubleSupplier;

/** Two CR servos + encoder (read through the intake port). Angle in degrees, CCW+. */
public class Turret {

    private static double savedZeroTicks = 0;
    private static boolean hasSavedZero = false;

    private final CRServo servo1, servo2;
    private final DoubleSupplier ticks;
    private double zeroTicks;

    private double angleDeg = 0, velDps = 0, targetDeg = 0, desiredDeg = 0;
    private double chassisOmegaDps = 0;
    private double lastAngle = 0, lastP1 = Double.NaN;
    private long lastNs = 0;

    public Turret(HardwareMap hw, DoubleSupplier ticks) {
        servo1 = hw.get(CRServo.class, "aimer1");
        servo2 = hw.get(CRServo.class, "aimer2");
        this.ticks = ticks;

        zeroTicks = (TurretConfig.carryTurretZero && hasSavedZero)
                ? savedZeroTicks : ticks.getAsDouble();
        savedZeroTicks = zeroTicks;
        hasSavedZero = true;

        angleDeg = readAngle();
        lastAngle = angleDeg;
        targetDeg = angleDeg;        // hold where it is until told to track
        desiredDeg = angleDeg;
    }

    /** Ticks to degrees (relative to the zero). */
    public static double ticksToDeg(double t) {
        double deg = t / TurretConfig.encoderTicksPerRev * 360.0 / TurretConfig.encoderRevsPerTurretRev;
        return TurretConfig.invertEncoder ? -deg : deg;
    }

    private double readAngle() {
        return ticksToDeg(ticks.getAsDouble() - zeroTicks) + TurretConfig.turretZeroOffsetDeg;
    }

    /**
     * Call every loop.
     * @param desired  turret angle that points at the goal (deg, relative to the chassis)
     * @param omegaDps chassis rotation rate (deg/s)
     * @param tracking true = chase desired, false = hold the last target
     */
    public void update(double desired, double omegaDps, boolean tracking) {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0 : (now - lastNs) / 1e9;
        lastNs = now;

        angleDeg = readAngle();
        if (dt > 0 && dt < 0.25) velDps = 0.7 * velDps + 0.3 * ((angleDeg - lastAngle) / dt);
        lastAngle = angleDeg;
        chassisOmegaDps = omegaDps;

        if (tracking) {
            desiredDeg = wrap(desired);
            double lim = TurretConfig.turretLimitDeg;
            targetDeg = Math.max(-lim, Math.min(lim, desiredDeg));
        }

        double err = targetDeg - angleDeg;
        double power = 0;
        if (Math.abs(err) > TurretConfig.deadbandDeg) {
            power = TurretConfig.kP * err
                    - TurretConfig.kD * velDps
                    + Math.copySign(TurretConfig.kS, err);
        }
        // Counter-rotate against the chassis spin so the aim holds while the robot turns
        if (tracking) power -= TurretConfig.turretOmegaFF * omegaDps;

        // Don't push further past the travel limit
        double hard = TurretConfig.turretLimitDeg + 5;
        if (angleDeg > hard && power > 0) power = 0;
        if (angleDeg < -hard && power < 0) power = 0;

        power = Math.max(-TurretConfig.maxPower, Math.min(TurretConfig.maxPower, power));
        setServos(power);
    }

    private void setServos(double p) {
        if (TurretConfig.invertServos) p = -p;
        if (p == lastP1) return;
        lastP1 = p;
        servo1.setPower(p);
        servo2.setPower(TurretConfig.servo2Inverted ? -p : p);
    }

    /** On the goal (not just the clamped target) and not moving in the field frame. */
    public boolean isOnTarget(double tolDeg) {
        double fieldRate = velDps + chassisOmegaDps;   // ~0 when the turret is cancelling the chassis spin
        return Math.abs(desiredDeg - angleDeg) < tolDeg
                && Math.abs(fieldRate) < TurretConfig.aimMaxOmegaDeg;
    }

    /** Treat the current position as 0 (turret centered by hand). */
    public void rezero() {
        zeroTicks = ticks.getAsDouble();
        savedZeroTicks = zeroTicks;
        hasSavedZero = true;
        angleDeg = TurretConfig.turretZeroOffsetDeg;
        lastAngle = angleDeg;
        targetDeg = angleDeg;
        desiredDeg = angleDeg;
    }

    public void stop() { setServos(0); }

    public double getAngleDeg() { return angleDeg; }
    public double getTargetDeg() { return targetDeg; }
    public double getDesiredDeg() { return desiredDeg; }
    public boolean atLimit() { return Math.abs(desiredDeg) > TurretConfig.turretLimitDeg; }

    private static double wrap(double d) {
        d = d % 360.0;
        if (d >= 180) d -= 360;
        if (d < -180) d += 360;
        return d;
    }
}