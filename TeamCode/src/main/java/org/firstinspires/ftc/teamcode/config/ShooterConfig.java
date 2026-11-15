package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConfig {

    // Target flywheel velocity in encoder ticks/sec
    public static double targetVelocity = 1500;

    // Built-in motor controller velocity PIDF (RUN_USING_ENCODER).
    // kF is in controller units: start at 32767 / maxTicksPerSec.
    public static double kP = 10.0;
    public static double kI = 3.0;
    public static double kD = 0.0;
    public static double kF = 12.0;

    // "Ready to shoot" window, in ticks/sec
    public static double velocityTolerance = 50;
}