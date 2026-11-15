package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConfig;


/**
 * Turret - two linked, mirrored Axon servos driving a turret through a gear ratio.
 * When tracking is on, it keeps pointing at (targetX, targetY) using the robot pose,
 * so it follows the target while the robot drives and rotates.
 */
public class Turret {

    private static final int PWM_MIN_US = 500;
    private static final int PWM_MAX_US = 2500;

    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    private boolean tracking = false;
    private double trimDeg = 0;
    private double turretAngleDeg = 0; // last commanded, relative to turret center

    public Turret(HardwareMap hardwareMap) {
        servo1 = setup(hardwareMap, "aimer1");
        servo2 = setup(hardwareMap, "aimer2");
        setTurretAngle(0);
    }

    private static ServoImplEx setup(HardwareMap hardwareMap, String name) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, name);
        servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        return servo;
    }

    /** Call every loop with the latest robot pose. */
    public void update(Pose robotPose) {
        if (!tracking) return;

        double dx = TurretConfig.targetX - robotPose.x();
        double dy = TurretConfig.targetY - robotPose.y();

        double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
        double robotRelative = wrap180(fieldAngle - Math.toDegrees(robotPose.heading()));
        double turretRelative = wrap180(robotRelative - TurretConfig.turretZeroOffsetDeg) + trimDeg;

        setTurretAngle(turretRelative);
    }

    /** Point the turret at an angle relative to its center (deg, CCW+), clamped to its limits. */
    public void setTurretAngle(double deg) {
        double max = getMaxTurretAngleDeg();
        turretAngleDeg = Math.max(-max, Math.min(max, deg));

        double signed = TurretConfig.invertDirection ? -turretAngleDeg : turretAngleDeg;
        double half = TurretConfig.servoLimitDeg / 2.0;
        double servoDeg = half + signed * TurretConfig.gearRatio; // 0..servoLimitDeg

        servo1.setPosition(servoDeg / TurretConfig.servoFullRangeDeg);
        servo2.setPosition((TurretConfig.servoLimitDeg - servoDeg) / TurretConfig.servoFullRangeDeg); // mirrored
    }

    // ---------------- State ----------------

    public void toggleTracking() { tracking = !tracking; }
    public void setTracking(boolean on) { tracking = on; }
    public boolean isTracking() { return tracking; }

    public void adjustTrim(double deltaDeg) { trimDeg += deltaDeg; }
    public void resetTrim() { trimDeg = 0; }
    public double getTrimDeg() { return trimDeg; }

    public double getTurretAngleDeg() { return turretAngleDeg; }

    /** Max turret travel either side of center, set by servo travel and gear ratio. */
    public double getMaxTurretAngleDeg() {
        return (TurretConfig.servoLimitDeg / 2.0) / TurretConfig.gearRatio;
    }

    private static double wrap180(double deg) {
        return ((deg + 540) % 360) - 180;
    }
}