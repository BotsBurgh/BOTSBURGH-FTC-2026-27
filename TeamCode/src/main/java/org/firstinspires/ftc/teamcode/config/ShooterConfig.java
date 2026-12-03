
package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class ShooterConfig {
    public static double IDLE_VELOCITY = 0;
    public static double MIN_VELOCITY = 0;
    public static double MAX_VELOCITY = 1300;
    public static double kP = 385, kI = 0.0, kD = 0.0001, kF = 13.4;
    public static double velocityTolerance = 10;

    public static boolean manualMode = false;
    public static double manualVelocity = 1000;

    // v = a*d^3 + b*d^2 + c*d + e
    public static double regA = -0.000864166, regB = 0.219075, regC = -12.79361, regE = 1300.9839573;

    public static double distanceToGoal(Pose p) {
        double[] g = TurretConfig.goal(p);
        return Math.hypot(g[0] - p.x(), g[1] - p.y());
    }

    public static double velocityFor(double d) {
        return regA * d * d * d + regB * d * d + regC * d + regE;
    }

}
