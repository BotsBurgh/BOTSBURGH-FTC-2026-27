package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

import java.util.function.DoubleSupplier;

/**
 * Turret - two continuous-rotation Axon servos (facing each other) driving the turret.
 * Angle comes from a REV Through Bore Encoder; position PID drives both servos.
 *
 * The encoder is plugged into the intake motor's encoder port, so its tick count is supplied
 * by a DoubleSupplier (e.g. () -> intake.position()). The turret must be centered when this
 * is constructed (or call rezero()).
 *
 * When tracking is on, it aims at (targetX, targetY) using the robot pose.
 */
public class Turret {

    private final CRServo servo1;
    private final CRServo servo2;
    private final DoubleSupplier encoderTicks;
    private final ElapsedTime timer = new ElapsedTime();

    private double zeroTicks;

    // Off by default: a disabled turret never commands the servos, so OpModes that don't
    // use it can't move it. Enable it explicitly (setEnabled(true)).
    private boolean enabled = false;
    private boolean tracking = false;
    private double trimDeg = 0;

    private double angleDeg = 0;   // measured turret angle, relative to center
    private double targetDeg = 0;  // desired turret angle, relative to center
    private double lastAngleDeg = 0;
    private double integral = 0;
    private double lastOutput = 0;

    public Turret(HardwareMap hardwareMap, DoubleSupplier encoderTicks) {
        servo1 = hardwareMap.get(CRServo.class, "aimer1");
        servo2 = hardwareMap.get(CRServo.class, "aimer2");
        this.encoderTicks = encoderTicks;
        zeroTicks = encoderTicks.getAsDouble();
        timer.reset();
    }

    /** Call every loop with the latest robot pose. */
    public void update(Pose robotPose) {
        angleDeg = measureTurretAngle();

        if (!enabled) return;

        if (tracking) {
            double dx = TurretConfig.targetX - robotPose.x();
            double dy = TurretConfig.targetY - robotPose.y();

            double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
            // Wrap once, after the zero offset and trim are applied, so neither can push
            // the final angle outside [-180, 180).
            double turretRelative = wrapDegrees(fieldAngle - Math.toDegrees(robotPose.heading())
                    - TurretConfig.turretZeroOffsetDeg + trimDeg);

            setTurretAngle(turretRelative);
        }

        runPid();
    }

    private double measureTurretAngle() {
        double ticks = encoderTicks.getAsDouble() - zeroTicks;
        double deg = ticks / TurretConfig.encoderTicksPerRev * 360.0
                / TurretConfig.encoderRevsPerTurretRev;
        return TurretConfig.invertEncoder ? -deg : deg;
    }

    private void runPid() {
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0 || dt > 0.25) dt = 0.02;

        double error = targetDeg - angleDeg;

        double derivative = -(angleDeg - lastAngleDeg) / dt; // on measurement: no kick on target change
        lastAngleDeg = angleDeg;

        double output;
        if (Math.abs(error) <= TurretConfig.deadbandDeg) {
            integral = 0;
            output = 0;
        } else {
            if (TurretConfig.kI != 0) {
                integral += error * dt;
                double maxI = TurretConfig.integralLimit / Math.abs(TurretConfig.kI);
                integral = Math.max(-maxI, Math.min(maxI, integral));
            } else {
                integral = 0;
            }
            output = TurretConfig.kP * error
                    + TurretConfig.kI * integral
                    + TurretConfig.kD * derivative
                    + Math.copySign(TurretConfig.kS, error);
        }

        output = Math.max(-TurretConfig.maxPower, Math.min(TurretConfig.maxPower, output));

        // Hard limit: never push further out past the travel limit
        if (angleDeg >= TurretConfig.turretLimitDeg && output > 0) output = 0;
        if (angleDeg <= -TurretConfig.turretLimitDeg && output < 0) output = 0;

        lastOutput = output;
        drive(output);
    }

    private void drive(double power) {
        double p = TurretConfig.invertDirection ? -power : power;
        servo1.setPower(p);
        servo2.setPower(TurretConfig.servo2Inverted ? -p : p);
    }

    /** Aim the turret at an angle relative to center (deg, CCW+), clamped to its limits. */
    public void setTurretAngle(double deg) {
        double max = getMaxTurretAngleDeg();
        targetDeg = Math.max(-max, Math.min(max, deg));
    }

    public void stop() {
        lastOutput = 0;
        integral = 0;
        servo1.setPower(0);
        servo2.setPower(0);
    }

    /** Treat the current position as turret center (0 deg). */
    public void rezero() {
        zeroTicks = encoderTicks.getAsDouble();
        angleDeg = 0;
        lastAngleDeg = 0;
        targetDeg = 0;
        integral = 0;
    }

    // ---------------- State ----------------

    public void setEnabled(boolean on) {
        if (on && !enabled) {
            // Fresh start: no stale derivative/integral, and hold wherever it is right now
            integral = 0;
            lastAngleDeg = angleDeg;
            targetDeg = Math.max(-getMaxTurretAngleDeg(), Math.min(getMaxTurretAngleDeg(), angleDeg));
            timer.reset();
        }
        if (!on && enabled) stop();
        enabled = on;
    }

    public boolean isEnabled() { return enabled; }

    public void toggleTracking() { tracking = !tracking; }
    public void setTracking(boolean on) { tracking = on; }
    public boolean isTracking() { return tracking; }

    public void adjustTrim(double deltaDeg) { trimDeg += deltaDeg; }
    public void resetTrim() { trimDeg = 0; }
    public double getTrimDeg() { return trimDeg; }

    /** Measured turret angle from the through bore encoder. */
    public double getTurretAngleDeg() { return angleDeg; }
    public double getTargetAngleDeg() { return targetDeg; }
    public double getOutput() { return lastOutput; }

    public double getMaxTurretAngleDeg() { return TurretConfig.turretLimitDeg; }

    /** Wraps any angle (deg) into [-180, 180). */
    private static double wrapDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped >= 180.0) {
            wrapped -= 360.0;
        } else if (wrapped < -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }
}