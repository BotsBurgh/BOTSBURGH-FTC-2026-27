package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConfig {
    public static double IDLE_VELOCITY = 0;
    public static boolean idleSameAsShoot = false;   // true = flywheel idles at the current shot speed
    public static double MIN_VELOCITY = 500;
    public static double MAX_VELOCITY = 1300;
    public static double kP = 0;
    public static double kS = 0.05;               // power needed just to start turning
    public static double kV = 0;             // power per tick/s of target (see tuning below)
    public static double spinUpThreshold = 80;    // ticks/s below target to go full power
    public static double overspeedTolerance = 40; // ticks/s above target before coasting
    public static double filterAlpha = 0.5;       // 1 = no smoothing, lower = smoother
    public static double velocityTolerance = 5;
    public static double manualHood = 0.3;
    public static double stableMs = 100;

    public static boolean manualMode = true;        // true = ignore the table, shoot at manualVelocity
    public static double manualVelocity = 1100;

    public static boolean voltageComp = true;
    public static double nominalVoltage = 13.0;   // battery voltage at which you tuned kF

    // Sorted by distance (in). All three arrays must be the same length. FILL IN with measured data.
    public static double[] tableD = {40, 55, 70, 85, 100, 120};
    public static double[] tableV = {1000, 1060, 1120, 1180, 1240, 1300};  //flywheelticks
    public static double[] tableH = {0.20, 0.25, 0.30, 0.35, 0.40, 0.45};   //hood pos

    public static double velocityFor(double d) { return lerp(tableD, tableV, d); }
    public static double hoodFor(double d)     { return lerp(tableD, tableH, d); }

    /** Idle target, given the speed the shooter would use when shooting. */
    public static double idleVelocityFor(double shootVelocity) {
        return idleSameAsShoot ? shootVelocity : IDLE_VELOCITY;
    }

    private static double lerp(double[] xs, double[] ys, double x) {
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return 0;
        if (x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n -1];

        for (int i = 0; i < n - 1; i++) {
            if (x <= xs[i + 1]) {
                double span = xs[i + 1] - xs[i];
                if (span < 1e-9) return ys[i + 1];
                double t = (x - xs[i]) / span;
                return ys[i] + t * (ys[i + 1] - ys[i]);
            }
        }
        return ys[n - 1];
    }
}