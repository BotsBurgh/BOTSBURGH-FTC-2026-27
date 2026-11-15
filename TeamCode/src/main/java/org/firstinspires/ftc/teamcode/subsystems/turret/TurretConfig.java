package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {

    // Target (goal) position in Pedro field coordinates (inches). SET THESE.
    public static double targetX = 12;
    public static double targetY = 132;

    // Servo degrees per 1 turret degree (turret teeth / servo gear teeth).
    // Example: servo drives a 1:2 step-up => ratio 2.0 means servo turns 2 deg per turret deg.
    public static double gearRatio = 1.0;

    // Turret angle (deg, CCW+) that points straight out the front of the robot when centered.
    // Centered = servos at the middle of their 180 deg travel.
    public static double turretZeroOffsetDeg = 0;

    // Flip if the turret turns the wrong way
    public static boolean invertDirection = false;

    // Servo geometry
    public static double servoFullRangeDeg = 355.0; // 500-2500 us PWM span
    public static double servoLimitDeg = 180.0;     // allowed travel, centered on the middle

    // Driver trim, adjusted with the dpad (deg)
    public static double trimStepDeg = 1.0;
}