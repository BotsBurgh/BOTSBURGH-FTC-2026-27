package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class TurretConfig {

    // ---- Two aim zones, split on x ----
    public static double splitX = 72;                       // x <= splitX -> zone A, else zone B
    public static double aX = 54.5, aY = 54.5, aTrimDeg = 0, aVel = -0;
    public static double bX = 54.8809, bY = 90.2935, bTrimDeg = 0, bVel = 0;

    // ---- Turret (two CR servos + through-bore encoder read via intake.position()) ----
    public static boolean turretMotorEnabled = true;   // false = old behavior (chassis rotates to aim)
    public static double shooterOffsetDeg = 0;       // chassis front -> where the turret points at angle 0
    public static boolean carryTurretZero = true;      // keep the same zero from auto into teleop
    public static double turretZeroOffsetDeg = 0;      // angle the turret is at when zeroed

    // ticks -> degrees:  deg = ticks / encoderTicksPerRev * 360 / encoderRevsPerTurretRev
    public static double encoderTicksPerRev = 8192;    // through bore
    public static double encoderRevsPerTurretRev = 1;   // FILL IN
    public static boolean invertEncoder = false;       // flip if the angle goes the wrong way
    public static boolean invertServos = false;        // flip if it runs away from the target
    public static boolean servo2Inverted = true;       // the two servos face each other

    public static double turretLimitDeg = 170;         // travel limit either side of zero
    public static double kP = 0.02, kD = 0.0008, kS = 0.05;
    public static double deadbandDeg = 0.4;            // no output inside this error
    public static double maxPower = 0.3;               // raise after the first safe test
    public static double turretOmegaFF = 0.003;        // power per deg/s of chassis rotation (tune this)

    // ---- Aim checks ----
    public static double aimToleranceDeg = 1.5;
    public static double aimMaxOmegaDeg = 10;          // turret (field-frame) rate must be below this
    public static double aimSettleMs = 80;

    // ---- Old chassis-aim fallback (turretMotorEnabled = false) ----
    public static double aimKP = 0.7, aimKD = 0.05, aimMinPower = 0.08, aimMaxTurn = 0.7;
    public static double aimCancelInput = 0.25;

    // ---- Trim you can edit ----
    public static double globalTrimDeg = 0;            // adds to every zone (live in Panels)

    /** Extra trim in degrees (+ = more clockwise). Edit this to add your own rules. */
    public static double extraTrimDeg(Pose p) {
        double t = globalTrimDeg;
        // Examples (uncomment / edit):
        // if (p.y() > 100) t += 0.5;                  // far-field correction
        // t += 0.01 * (p.x() - 72);                   // gentle slope across the field
        return t;
    }

    /** {aimX, aimY, trimDeg, velTrim} for the zone the robot is in. */
    public static double[] zone(Pose p) {
        double extra = extraTrimDeg(p);
        if (p.x() <= splitX) return new double[]{aX, aY, aTrimDeg + extra, aVel};
        return new double[]{bX, bY, bTrimDeg + extra, bVel};
    }

    public static String zoneName(Pose p) { return p.x() <= splitX ? "A (low x)" : "B (high x)"; }
}
