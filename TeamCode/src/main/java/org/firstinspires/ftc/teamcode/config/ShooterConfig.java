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

    // Lookup table: distances (in, ascending) and matching velocities (ticks/s).
    // Starting values come from the old regression. REPLACE with measured shots.
    public static double[] distances  = { 10,  20,   30,   40,   50,   60,   70,   80,   90};
    public static double[] velocities = {818, 999, 1068, 1093, 1117, 1164, 1239, 1325, 1383};

    public static double distanceToGoal(Pose p) {
        double[] z = TurretConfig.zone(p);
        return Math.hypot(z[0] - p.x(), z[1] - p.y());
    }

    /** Linear interpolation between table points; holds the end values outside the table. */
    public static double velocityFor(double d) {
        int n = Math.min(distances.length, velocities.length);
        if (d <= distances[0]) return velocities[0];
        for (int i = 1; i < n; i++) {
            if (d <= distances[i]) {
                double f = (d - distances[i - 1]) / (distances[i] - distances[i - 1]);
                return velocities[i - 1] + f * (velocities[i] - velocities[i - 1]);
            }
        }
        return velocities[n - 1];
    }
}