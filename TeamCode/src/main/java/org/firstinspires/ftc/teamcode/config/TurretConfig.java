package org.firstinspires.ftc.teamcode.config;
import com.pedropathing.math.Pose;
import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {
    public static double targetX = 54.5, targetY = 54.5;
    public static double target2X = 54.8809, target2Y = 90.2935;
    public static double splitY = 67.67;           // above this, use goal 2

    public static double servo1HoldPos = 0.5, servo2HoldPos = 0.5;

    public static double shooterOffsetDeg = 180;   // robot front -> direction shooter fires
    public static double aimKP = 0.7, aimKD = 0.05, aimMinPower = 0.08, aimMaxTurn = 0.7;
    public static double aimToleranceDeg = 1.5;
    public static double aimCancelInput = 0.25;    // stick input that cancels aim

    public static double splitX = 72;      // left/right divider
    public static double aimMaxOmegaDeg = 10;   // must be rotating slower than this (deg/s)
    public static double aimSettleMs = 80;      // must stay in tolerance this long
// splitY (67.67) already exists: below/above divider

    // Quadrant 0 = low-y, low-x | 1 = low-y, high-x | 2 = high-y, low-x | 3 = high-y, high-x
// aimX/aimY = point to aim at, trim = degrees (+ = shooter points more clockwise), vel = ticks/s added
    public static double q0X = 52, q0Y = 54.5, q0Trim = 6.5, q0Vel = -5;
    public static double q1X = 52, q1Y = 54.5, q1Trim = 5, q1Vel = -6;
    public static double q2X = 59, q2Y = 88, q2Trim = 0, q2Vel = 0;
    public static double q3X = 57, q3Y = 88, q3Trim = 0, q3Vel = 0;

    /**
     * Returns {aimX, aimY, aimTrimDeg, velTrim} for the quadrant the robot is in.
     */
    public static double[] zone(Pose p) {
        int q;
        if (p.y()>splitY&&p.x()>splitX){
            q = 2;
            return new double[]{q2X, q2Y, q2Trim, q2Vel};
        }
        if (p.y()<splitY&&p.x()>splitX){
            q = 1;
            return new double[]{q1X, q1Y, q1Trim, q1Vel};
        }
        if (p.y()<splitY&&p.x()<splitX){
            q = 0;
            return new double[]{q0X, q0Y, q0Trim, q0Vel};
        }
        if (p.y()>splitY&&p.x()<splitX){
            q = 3;
            return new double[]{q3X, q3Y, q3Trim, q3Vel};
        }
        return new double[0];
    }

//        switch (q) {
//            case 0:
//                return new double[]{q0X, q0Y, q0Trim, q0Vel};
//            case 1:
//                return new double[]{q1X, q1Y, q1Trim, q1Vel};
//            case 2:
//                return new double[]{q2X, q2Y, q2Trim, q2Vel};
//            default:
//                return new double[]{q3X, q3Y, q3Trim, q3Vel};
//        }



}