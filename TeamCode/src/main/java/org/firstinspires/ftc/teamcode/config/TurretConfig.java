package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {

    // Target (goal) position in Pedro field coordinates (inches), from 145 cm x / 110 cm y
    public static double targetX = 145.0 / 2.54;  // ~57.09 in
    public static double targetY = 110.0 / 2.54;  // ~43.31 in

    // ---- Through Bore Encoder (read through the intake motor's encoder port) ----
    public static double encoderTicksPerRev = 8192;      // REV Through Bore, quadrature
    public static double encoderRevsPerTurretRev = 1.0;  // 1.0 if mounted on the turret output
    public static boolean invertEncoder = false;         // flip if angle goes the wrong way

    // Turret angle (deg, CCW+) that points out the front of the robot when centered at init
    public static double turretZeroOffsetDeg = 0;

    // Flip the motor output direction (separate from invertEncoder!)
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
    public static double maxPower = 0.5;     // raise after the first safe test

    // Driver trim, adjusted with the dpad (deg)
    public static double trimStepDeg = 1.0;
}