
package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class ShooterConfig {
    public static double IDLE_VELOCITY = 1160;
    public static double MIN_VELOCITY = 900;
    // true = idle at the same speed as shooting (flywheel stays spun up); false = IDLE_VELOCITY
    public static boolean idleSameAsShoot = false;

    /** Idle target, given the speed the shooter would use when shooting. */
    public static double idleVelocityFor(double shootVelocity) {
        return idleSameAsShoot ? shootVelocity : IDLE_VELOCITY;
    }
    public static double MAX_VELOCITY = 1300;
    public static double kP = 415, kI = 0.0, kD = 0.001, kF = 13.8;
    public static double velocityTolerance = 10;
    public static double stableMs = 100;

    public static boolean manualMode = false;
    public static double manualVelocity = 1100;

    // v = a*d^3 + b*d^2 + c*d + e
    public static double regA = -0.0000864003, regB = 0.0195991, regC = -1.51581, regE = 51.13532,regF = 442.42674;

    public static double distanceToGoal(Pose p) {
        double[] z = TurretConfig.zone(p);
        return Math.hypot(z[0] - p.x(), z[1] - p.y());
    }

    public static double velocityFor(double d) {
        return regA * d * d * d *d+ regB * d  *d*d + regC * d*d + regE*d+regF;
    }

}
