package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConfig {

    // Target flywheel velocity in encoder ticks/sec
    public static double targetVelocity = 1150;


    public static double kP = 130;
    public static double kI = 0.0;
    public static double kD = 0.00001;
    public static double kF = 13.8;

    // "Ready to shoot" window, in ticks/sec
    public static double velocityTolerance = 10;
}