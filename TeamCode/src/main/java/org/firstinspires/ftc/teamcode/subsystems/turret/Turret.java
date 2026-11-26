package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

import java.util.function.DoubleSupplier;

/**
 * Turret - two Axon servos in SERVO MODE (facing each other) that hold the turret at its zero
 * position forever. They are commanded to the hold positions as soon as this is built, and
 * re-commanded only if the positions in TurretConfig change (live tuning in Panels).
 *
 * Tracking, trim and the PID are gone: the turret never aims. The old tracking methods are
 * kept as no-ops so the OpModes still compile.
 *
 * The Through Bore Encoder (read via the intake motor's encoder port) is kept for telemetry
 * only: it reports the turret angle but does not control anything.
 *
 * Face-the-goal assist (turns the whole robot) still lives here.
 */
public class Turret {

    private static final int PWM_MIN_US = 500;
    private static final int PWM_MAX_US = 2500;

    private final ServoImplEx servo1;
    private final ServoImplEx servo2;
    private final DoubleSupplier encoderTicks;

    private double zeroTicks;
    private double angleDeg = 0; // measured turret angle (telemetry only)

    // Last positions sent, so we only write when they change
    private double appliedPos1 = Double.NaN;
    private double appliedPos2 = Double.NaN;

    // ---- Whole-robot "face the goal" assist (turns the drivetrain, not the turret) ----
    private boolean facingGoal = false;
    private double lastFaceErrRad = 0;
    private long lastFaceNs = 0;
    private double faceErrDeg = 0;

    public Turret(HardwareMap hardwareMap, DoubleSupplier encoderTicks) {
        servo1 = setup(hardwareMap, "aimer1");
        servo2 = setup(hardwareMap, "aimer2");
        this.encoderTicks = encoderTicks;
        zeroTicks = encoderTicks.getAsDouble();
//        Pose p = robot.getPose();

        applyHold(); // hold the zero position from the moment the robot is built (init)
    }

    private static ServoImplEx setup(HardwareMap hardwareMap, String name) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, name);
        servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        return servo;
    }

    /** Call every loop. Keeps the hold positions applied and updates the telemetry angle. */
    public void update(Pose robotPose) {
        angleDeg = measureTurretAngle();
        applyHold();
    }

    private void applyHold() {
        double p1 = TurretConfig.servo1HoldPos;
        double p2 = TurretConfig.servo2HoldPos;
        if (p1 != appliedPos1) {
            servo1.setPosition(p1);
            appliedPos1 = p1;
        }
        if (p2 != appliedPos2) {
            servo2.setPosition(p2);
            appliedPos2 = p2;
        }
    }

    private double measureTurretAngle() {
        double ticks = encoderTicks.getAsDouble() - zeroTicks;
        double deg = ticks / TurretConfig.encoderTicksPerRev * 360.0
                / TurretConfig.encoderRevsPerTurretRev;
        return TurretConfig.invertEncoder ? -deg : deg;
    }

    /** Treat the current encoder position as 0 deg (telemetry only). */
    public void rezero() {
        zeroTicks = encoderTicks.getAsDouble();
        angleDeg = 0;
    }

    // ---------------- Face the goal (whole robot) ----------------

    public void toggleFaceGoal() {
        facingGoal = !facingGoal;
        lastFaceNs = 0; // no derivative spike on the first loop
    }

    public void startFaceGoal() {
        facingGoal = true;
        lastFaceNs = 0;
    }

    public void cancelFaceGoal() { facingGoal = false; }
    public boolean isFacingGoal() { return facingGoal; }
    public double getFaceErrorDeg() { return faceErrDeg; }

    /**
     * Turn command for the drivetrain that rotates the robot to face the goal.
     * Pass the driver's own turn input: if they move the stick the assist cancels and their
     * input is returned. Ends itself (and returns the driver's input) once aligned.
     * Translation is untouched, so this only replaces rotation.
     */
    public double faceGoalTurn(Pose pose, double driverTurn) {
        if (!facingGoal) return driverTurn;

        if (Math.abs(driverTurn) > TurretConfig.faceGoalCancelInput) {
            facingGoal = false;
            return driverTurn;
        }

        double targetX;
        double targetY;

        if (pose.x() > 67.67) {
            targetX = TurretConfig.target2X;
            targetY = TurretConfig.target2Y;
        } else {
            targetX = TurretConfig.targetX;
            targetY = TurretConfig.targetY;
        }

        double goalHeading = Math.atan2(
                targetY - pose.y(),
                targetX - pose.x()
        );        // + = rotate counterclockwise
        faceErrDeg = wrapDegrees(Math.toDegrees(goalHeading - pose.heading())
                - TurretConfig.faceGoalHeadingOffsetDeg);

        if (Math.abs(faceErrDeg) < TurretConfig.faceGoalToleranceDeg) {
            facingGoal = false;
            return driverTurn;
        }

        double errRad = Math.toRadians(faceErrDeg);

        long now = System.nanoTime();
        double dt = lastFaceNs == 0 ? 0 : (now - lastFaceNs) / 1e9;
        double deriv = (dt > 0 && dt < 0.25) ? (errRad - lastFaceErrRad) / dt : 0;
        lastFaceNs = now;
        lastFaceErrRad = errRad;

        double out = TurretConfig.faceGoalKP * errRad
                + TurretConfig.faceGoalKD * deriv
                + Math.copySign(TurretConfig.faceGoalMinPower, errRad);

        return Math.max(-TurretConfig.faceGoalMaxTurn, Math.min(TurretConfig.faceGoalMaxTurn, out));
    }

    // ---------------- Compatibility no-ops (turret is fixed at zero) ----------------

    public void setEnabled(boolean on) { }
    public boolean isEnabled() { return true; }

    public void toggleTracking() { }
    public void setTracking(boolean on) { }
    public boolean isTracking() { return false; }

    public void setTurretAngle(double deg) { }

    public void adjustTrim(double deltaDeg) { }
    public void resetTrim() { }
    public double getTrimDeg() { return 0; }

    /** Servos hold their position on their own; there is nothing to stop. */
    public void stop() { }

    // ---------------- Telemetry ----------------

    /** Measured turret angle from the through bore encoder (telemetry only). */
    public double getTurretAngleDeg() { return angleDeg; }
    public double getTargetAngleDeg() { return 0; }
    public double getOutput() { return 0; }

    public double getMaxTurretAngleDeg() { return TurretConfig.turretLimitDeg; }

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