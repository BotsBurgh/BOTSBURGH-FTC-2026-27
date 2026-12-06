package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Velocity-compensated shot solver (shoot on the move).
 * Input: robot pose + field velocity. Output: aim heading, effective distance, flywheel ticks/s.
 */
@Configurable
public class ShotSolver {

    // ---- Tunables (live in Panels) ----
    public static boolean enabled = false;        // OFF = old behavior exactly
    public static double latencySec = 0.05;       // pose projected this far ahead (loop + release delay)
    public static double minSpeed = 2.0;          // in/s, below this treat as stationary

    // Time of flight: simple model (default) or projectile physics
    public static double tofBase = 0.15, tofPerInch = 0.0167;
    public static boolean usePhysicsTof = false;
    public static double goalHeightIn = 20;       // goal height above launch point (in) - MEASURE
    public static double launchAngleDeg = 12;     // fixed launch angle above horizontal - MEASURE
    public static double G = 386.1;               // in/s^2

    public static double minDist = 20, maxDist = 150;

    // ---- Outputs ----
    private boolean valid = false;
    private double aimAngle = 0;      // field angle (rad) the shooter should point
    private double effDistance = 0;   // static-equivalent distance (in)
    private double flywheel = 0;      // ticks/s
    private double flightTime = 0;

    public void update(Pose p, double vx, double vy) {
        double[] z = TurretConfig.zone(p);
        double gx = z[0], gy = z[1];

        // 1. Project the pose forward by the latency
        double px = p.x() + vx * latencySec;
        double py = p.y() + vy * latencySec;

        double dx = gx - px, dy = gy - py;
        double x = Math.hypot(dx, dy);
        double line = Math.atan2(dy, dx);

        double speed = Math.hypot(vx, vy);
        double vToward = 0, vTan = 0;
        if (speed >= minSpeed) {
            double th = Math.atan2(vy, vx) - line;      // velocity angle relative to line of sight
            vToward = Math.cos(th) * speed;             // + = moving toward goal
            vTan = Math.sin(th) * speed;                // + = moving left of the line
        }

        // 2. Time of flight to the goal
        double t = flightTimeFor(x);
        if (t < 0.05) t = 0.05;

        // 3. Compensate the ball's horizontal velocity for robot motion
        double vxComp = x / t - vToward;                // radial: add robot radial velocity
        if (vxComp < 1) vxComp = 1;                     // robot outrunning the ball, avoid nonsense
        double vxNew = Math.hypot(vxComp, vTan);        // tangential: vector sum

        // 4. Fixed hood => angle is clamped, so new speed comes from the new distance
        double xNew = vxNew * t;

        // 5. Aim offset (robot heading change): aim against the sideways motion
        double offset = Math.atan2(vTan, vxComp);
        aimAngle = line - offset;

        effDistance = Math.max(minDist, Math.min(maxDist, xNew));
        flywheel = ShooterConfig.velocityFor(effDistance) + z[3];
        flightTime = t;
        valid = x >= minDist && x <= maxDist;
    }

    private double flightTimeFor(double x) {
        if (usePhysicsTof) {
            double a = Math.toRadians(launchAngleDeg);
            double denom = 2 * Math.cos(a) * Math.cos(a) * (x * Math.tan(a) - goalHeightIn);
            if (denom > 1e-6) {
                double v0 = Math.sqrt(G * x * x / denom);
                return x / (v0 * Math.cos(a));
            }
        }
        return tofBase + tofPerInch * x;
    }

    public boolean isValid() { return valid; }
    public double getAimAngle() { return aimAngle; }
    public double getEffDistance() { return effDistance; }
    public double getFlywheel() { return flywheel; }
    public double getFlightTime() { return flightTime; }
}