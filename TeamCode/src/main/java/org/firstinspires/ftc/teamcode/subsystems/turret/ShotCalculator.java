package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/** Pure math: pose + velocity in, ShotSolution out. No hardware. */
@Configurable
public class ShotCalculator {

    // ---- Shoot on the move (off by default) ----
    public static boolean sotmEnabled = false;
    public static double latencySec = 0.05;   // pose projected this far ahead
    public static double minSpeed = 2.0;      // in/s, below this treat as stationary
    public static double tofK = 11.7;         // time of flight = tofK * distance / flywheelTicks

    public static double minDist = 20, maxDist = 150;

    private static final double MAX_TRIM_RAD = Math.toRadians(10);

    private final ShotSolution sol = new ShotSolution();
    private double distOverride = Double.NaN;   // e.g. from the Limelight
    private double driverTrimRad = 0;           // gamepad2 correction

    // ---------------- Solve ----------------

    public ShotSolution solve(Pose p, double vx, double vy) {
        double[] z = TurretConfig.zone(p);      // {goalX, goalY, trimDeg, velTrim}
        double dx = z[0] - p.x(), dy = z[1] - p.y();

        double distance = Math.hypot(dx, dy);
        double aimAngle = Math.atan2(dy, dx);
        double effDist = distance;

        if (sotmEnabled && distance >= minDist && distance <= maxDist) {
            double px = p.x() + vx * latencySec, py = p.y() + vy * latencySec;
            double ddx = z[0] - px, ddy = z[1] - py;
            double x = Math.hypot(ddx, ddy);
            double line = Math.atan2(ddy, ddx);

            double speed = Math.hypot(vx, vy);
            double vToward = 0, vTan = 0;
            if (speed >= minSpeed) {
                double th = Math.atan2(vy, vx) - line;
                vToward = Math.cos(th) * speed;      // + = moving toward the goal
                vTan = Math.sin(th) * speed;         // + = moving left of the line of sight
            }

            double t = Math.max(0.05, tofK * x / Math.max(ShooterConfig.velocityFor(x), 300));
            double vxComp = Math.max(1, x / t - vToward);
            double xNew = Math.hypot(vxComp, vTan) * t;

            aimAngle = line - Math.atan2(vTan, vxComp);
            effDist = Math.max(minDist, Math.min(maxDist, xNew));
        }

        if (!Double.isNaN(distOverride)) effDist = distOverride;

        double err = aimAngle - p.heading()
                - Math.toRadians(TurretConfig.shooterOffsetDeg + z[2]) + driverTrimRad;

        sol.distance = distance;
        sol.effDistance = effDist;
        sol.aimAngleRad = aimAngle;
        sol.aimErrorRad = Math.atan2(Math.sin(err), Math.cos(err));
        sol.flywheel = ShooterConfig.manualMode
                ? ShooterConfig.manualVelocity
                : ShooterConfig.velocityFor(effDist) + z[3];
        sol.hood = ShooterConfig.manualMode ? ShooterConfig.manualHood : ShooterConfig.hoodFor(effDist);
        sol.valid = distance >= minDist && distance <= maxDist;
        return sol;
    }
    public static boolean hoodCompEnabled = true;
    public static double hoodCompGain = 1.0;        // hood units removed per 100% speed loss
    public static double hoodCompDeadband = 0.01;   // ignore drops under 1%
    public static double hoodCompMaxLoss = 0.15;    // cap at 15% loss (stops spin-up from slamming the hood)

    /** Lower the hood in proportion to how far the flywheel has sagged below target. */
    public static double compensateHood(double hood, double actualVel, double targetVel, boolean feeding) {
        if (!hoodCompEnabled || !feeding || targetVel < 1) return hood;

        double loss = 1.0 - actualVel / targetVel;   // 0 = on target, 0.1 = 10% slow
        if (loss < hoodCompDeadband) return hood;    // on target or above: no change
        loss = Math.min(loss, hoodCompMaxLoss);

        return Math.max(0.0, Math.min(1.0, hood - hoodCompGain * loss));
    }

    // ---------------- Inputs you can change ----------------

    public void setDistanceOverride(double d) { distOverride = d; }
    public void clearDistanceOverride() { distOverride = Double.NaN; }

    public void adjustAimTrimDeg(double deg) {
        driverTrimRad = Math.max(-MAX_TRIM_RAD, Math.min(MAX_TRIM_RAD, driverTrimRad + Math.toRadians(deg)));
    }
    public void resetAimTrim() { driverTrimRad = 0; }
    public double getAimTrimDeg() { return Math.toDegrees(driverTrimRad); }
}