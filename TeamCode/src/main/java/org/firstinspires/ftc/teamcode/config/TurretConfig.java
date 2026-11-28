package org.firstinspires.ftc.teamcode.config;
import com.pedropathing.math.Pose;
import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {

    // Target (goal) position in Pedro field coordinates (inches), from 145 cm x / 110 cm y
    public static double targetX = 52 ;//51
    public static double targetY = -50.5;//-41

    public static double target2X = 88.92; //87
    public static double target2Y = -53.92;//-47



    // ---- Through Bore Encoder (read through the intake motor's encoder port) ----
    public static double encoderTicksPerRev = 8192;      // REV Through Bore, quadrature
    // 40T gear on the encoder meshes with the 155T turret gear: 155 / 40 = 3.875 encoder revs per turret rev
    public static double encoderRevsPerTurretRev = 155.0 / 40.0;
    public static boolean invertEncoder = false;         // flip if angle goes the wrong way

    // Turret angle (deg, CCW+) that points out the front of the robot when centered at init
    public static double turretZeroOffsetDeg = 0;

    // Flip the motor output direction (separate from invertEncoder!)
    public static boolean invertDirection = false;

    // ---- Servo mode: positions (0..1) the Axons hold forever. Live in Panels. ----
    // The Axons face each other, so for a centered turret they are usually mirrored
    // (e.g. 0.5 and 0.5, or 0.3 and 0.7). Find the pair that holds the turret at zero.
    public static double servo1HoldPos = 0.5;
    public static double servo2HoldPos = 0.5;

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

    // Angle the turret holds in TeleopTracking's hold mode (Y). 0 = center. Live in Panels,
    // so you can also use it for step tests (hold 0, then 30, then 0 ...).
    public static double holdAngleDeg = 0;

    // ---- Face-the-goal assist: turns the whole robot toward the goal (turret not used) ----
    // Heading controller output is a turn command in [-1, 1]; error is in radians.
    public static double faceGoalKP = 0.9;
    public static double faceGoalKD = 0.05;
    public static double faceGoalMinPower = 0.08;     // breaks static friction near the target
    public static double faceGoalMaxTurn = 0.7;
    public static double faceGoalToleranceDeg = 2.0;  // done when within this
    // Driver rotation input that cancels it. Kept high enough that clicking the right stick
    // (R3, which starts the shoot sequence) doesn't cancel the aim by nudging the stick.
    public static double faceGoalCancelInput = 0.25;
    // Angle (deg, CCW+) from the robot's front to the direction the shooter fires. 0 = front.
    public static double faceGoalHeadingOffsetDeg = 180;
}