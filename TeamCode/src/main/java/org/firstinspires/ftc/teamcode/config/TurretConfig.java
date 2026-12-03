package org.firstinspires.ftc.teamcode.config;
import com.pedropathing.math.Pose;
import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {
    public static double targetX = 52, targetY = 54.5;
    public static double target2X = 59, target2Y = 88;
    public static double splitY = 67.67;           // above this, use goal 2

    public static double servo1HoldPos = 0.5, servo2HoldPos = 0.5;

    public static double shooterOffsetDeg = 180;   // robot front -> direction shooter fires
    public static double aimKP = 0.7, aimKD = 0.05, aimMinPower = 0.08, aimMaxTurn = 0.7;
    public static double aimToleranceDeg = 1.5;
    public static double aimCancelInput = 0.25;    // stick input that cancels aim

    public static double[] goal(Pose p) {
        return p.y() > splitY ? new double[]{target2X, target2Y}
                : new double[]{targetX, targetY};
    }

}