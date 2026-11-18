package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {

    // Target (goal) position in Pedro field coordinates (inches). SET THESE.
    public static double targetX = 12;
    public static double targetY = 132;

    // Axon turns per 1 turret turn. 25:20:40:155 as a plain chain = 155/25 = 6.2
    // (compound 25->20 / 40->155 would be 3.1)
    public static double gearRatio = 6.2;

    // Turret angle (deg, CCW+) that points out the front of the robot when centered at init
    public static double turretZeroOffsetDeg = 0;

    // Flip if the turret turns the wrong way
    public static boolean invertDirection = false;

    // The two Axons face each other, so servo 2 is reversed relative to servo 1.
    // Flip if the pair fight each other instead of turning the turret.
    public static boolean servo2Inverted = true;

    // Hard travel limit either side of center (deg) - keep inside your wire/stop limits
    public static double turretLimitDeg = 170;

    // Position PID (output = CR servo power, input = turret degrees)
    public static double kP = 0.03;
    public static double kI = 0.0;
    public static double kD = 0.001;
    public static double kS = 0.05;          // minimum power to break static friction
    public static double integralLimit = 0.2;
    public static double deadbandDeg = 0.3;  // no output inside this error
    public static double maxPower = 1.0;

    // Driver trim, adjusted with the dpad (deg)
    public static double trimStepDeg = 1.0;
}