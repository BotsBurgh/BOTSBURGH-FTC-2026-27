
package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class ShooterConfig {
    public static double IDLE_VELOCITY = 1000;
    public static boolean idleAtShotSpeed = true;   // false = old fixed IDLE_VELOCITY
    public static double MIN_VELOCITY = 900;
    public static double MAX_VELOCITY = 1300;
    public static double kP = 385;
    public static double kI = 0.0;
    public static double kD = 0.0001;
    public static double kF = 13.4;
    public static boolean manualMode = false;
    public static double manualVelocity = 1000;
        public static double velocityTolerance = 10;
    public static boolean sotmEnabled = false;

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
        return -0.000864166 * d * d *d+ 0.219075 * d *d- 12.79361*d+1300.9839573;
    }//---SOTM---//
    public static double releaseDelay = 0.10;   // s between "fire" and ball leaving, tune
    public static double muzzleForward = 0;      // in, muzzle position relative to robot center
    public static double muzzleLeft = 0;         // in
    public static double tofBase = 0.15;         // s, tune
    public static double tofPerInch = 0.01666666666;     // s per inch, tune
    public static double minShotDist = 20;       // in
    public static double maxShotDist = 150;      // in

    public static double flightTime(double d) { return tofBase + tofPerInch * d; }

    public static double regressionFromDistance(double d) {
        return -0.000864166 * d * d * d + 0.219075 * d * d -12.79361 * d + 1296.63566;
    }

    public static double[] goalFor(double x) {
        return x > 67.67
                ? new double[]{TurretConfig.target2X, TurretConfig.target2Y}
                : new double[]{TurretConfig.targetX, TurretConfig.targetY};
    }
}
