
package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class ShooterConfig {
    public static double IDLE_VELOCITY = 900;
    public static double MIN_VELOCITY = 500;
    public static double MAX_VELOCITY = 1300;
    public static double kP = 376;
    public static double kI = 0.0;
    public static double kD = 0.00001;
    public static double kF = 13.8;
    public static boolean manualMode = false;
    public static double manualVelocity = 1000;
    public static double velocityTolerance = 5;

    public static double distanceToGoal(Pose p) {
        double targetX;
        double targetY;

        if (p.x() > 67.67) {
            targetX = TurretConfig.target2X;
            targetY = TurretConfig.target2Y;
        } else {
            targetX = TurretConfig.targetX;
            targetY = TurretConfig.targetY;
        }

        return Math.hypot(targetX - p.x(), targetY - p.y());
    }

    public static double regression(Pose p) {
        double d = distanceToGoal(p);
        return -0.000864166 * d * d *d+ 0.219075 * d *d- 12.79361*d+1296.63566;
    }
}
