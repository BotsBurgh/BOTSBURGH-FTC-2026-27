package org.firstinspires.ftc.teamcode.subsystems.turret;

/** Everything the robot needs for one shot, computed once per loop. */
public class ShotSolution {
    public double distance;      // straight-line distance to the goal (in)
    public double effDistance;   // distance used for speed/hood (after SOTM or a Limelight override)
    public double aimAngleRad;   // field angle the shooter should point
    public double aimErrorRad;   // how far to turn from now, + = CCW (includes zone + driver trims)
    public double flywheel;      // ticks/s
    public double hood;          // servo position
    public boolean valid;        // inside min/max shot distance
}