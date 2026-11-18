package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Turret - two continuous-rotation Axon MAX servos (facing each other) driving a turret through
 * a gear train. Angle comes from each Axon's analog feedback (unwrapped across turns) and a
 * position PID drives both servos. The turret must be centered when this is constructed.
 *
 * When tracking is on, it aims at (targetX, targetY) using the robot pose.
 */
public class Turret {

    /** One Axon's analog feedback, unwrapped so it counts full rotations. */
    private static class Axis {
        final AnalogInput enc;
        double lastRaw, unwrapped, zero;

        Axis(AnalogInput enc) {
            this.enc = enc;
            if (enc != null) {
                lastRaw = readRaw();
                unwrapped = lastRaw;
                zero = unwrapped;
            }
        }

        double readRaw() {
            return enc.getVoltage() / enc.getMaxVoltage() * 360.0;
        }

        void update() {
            if (enc == null) return;
            double raw = readRaw();
            double delta = raw - lastRaw;
            if (delta > 180) delta -= 360;
            if (delta < -180) delta += 360;
            unwrapped += delta;
            lastRaw = raw;
        }
        /** Total servo degrees turned since zero. */
        double relative() {
            return unwrapped - zero;
        }

        void rezero() {
            zero = unwrapped;
        }
    }

    private final CRServo servo1;
    private final CRServo servo2;
    private final Axis axis1;
    private final Axis axis2;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean tracking = false;
    private double trimDeg = 0;

    private double angleDeg = 0;   // measured turret angle, relative to center
    private double targetDeg = 0;  // desired turret angle, relative to center
    private double lastAngleDeg = 0;
    private double integral = 0;
    private double lastOutput = 0;

    public Turret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(CRServo.class, "aimer1");
        servo2 = hardwareMap.get(CRServo.class, "aimer2");
        axis1 = new Axis(hardwareMap.tryGet(AnalogInput.class, "enc1"));
        axis2 = new Axis(hardwareMap.tryGet(AnalogInput.class, "enc2"));
        timer.reset();
    }

    /** Call every loop with the latest robot pose. Must run fast so the encoders unwrap cleanly. */
    public void update(Pose robotPose) {
        axis1.update();
        axis2.update();
        angleDeg = measureTurretAngle();

        if (tracking) {
            double dx = TurretConfig.targetX - robotPose.x();
            double dy = TurretConfig.targetY - robotPose.y();

            double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
            double robotRelative = wrap180(fieldAngle - Math.toDegrees(robotPose.heading()));
            double turretRelative = wrap180(robotRelative - TurretConfig.turretZeroOffsetDeg) + trimDeg;

            setTurretAngle(turretRelative);
        }

        runPid();
    }

    private double measureTurretAngle() {
        double sign2 = TurretConfig.servo2Inverted ? -1 : 1;
        double sum = 0;
        int n = 0;
        if (axis1.enc != null) { sum += axis1.relative(); n++; }
        if (axis2.enc != null) { sum += sign2 * axis2.relative(); n++; }
        if (n == 0) return 0;

        double servoDeg = sum / n;
        double turretDeg = servoDeg / TurretConfig.gearRatio;
        return TurretConfig.invertDirection ? -turretDeg : turretDeg;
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
        axis1.rezero();
        axis2.rezero();
        angleDeg = 0;
        lastAngleDeg = 0;
        targetDeg = 0;
        integral = 0;
    }

    // ---------------- State ----------------

    public void toggleTracking() { tracking = !tracking; }
    public void setTracking(boolean on) { tracking = on; }
    public boolean isTracking() { return tracking; }

    public void adjustTrim(double deltaDeg) { trimDeg += deltaDeg; }
    public void resetTrim() { trimDeg = 0; }
    public double getTrimDeg() { return trimDeg; }

    /** Measured turret angle from the Axon feedback. */
    public double getTurretAngleDeg() { return angleDeg; }
    public double getTargetAngleDeg() { return targetDeg; }
    public double getOutput() { return lastOutput; }

    public double getMaxTurretAngleDeg() { return TurretConfig.turretLimitDeg; }

    private static double wrap180(double deg) {
        return ((deg + 540) % 360) - 180;
    }
}