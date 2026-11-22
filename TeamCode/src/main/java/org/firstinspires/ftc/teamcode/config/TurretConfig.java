package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable //so panels can use
public class TurretConfig {

    // we might need to adjust this
    public static double targetX = 145.0 / 2.54;  // ~57.09 in
    public static double targetY = 110.0 / 2.54;  // ~43.31 in

    // through bore encoder rev
    public static double encoderTicksPerRev = 8192;      // REV Through Bore, quadrature
    // 40T gear on the encoder meshes with the 155T turret gear: 155 / 40 = 3.875 encoder revs per turret rev
    public static double encoderRevsPerTurretRev = 155.0 / 40.0;
    public static boolean invertEncoder = false;         // flip if angle goes the wrong way

    // if balls fire at an angle for some reason
    public static double turretZeroOffsetDeg = 0;

    // Flip the motor output direction if they turn the wrong way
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
    public static double maxPower = 0.2;     // raise after the first safe test

    // Driver trim, adjusted with the dpad (deg)
    public static double trimStepDeg = 1.0;
}