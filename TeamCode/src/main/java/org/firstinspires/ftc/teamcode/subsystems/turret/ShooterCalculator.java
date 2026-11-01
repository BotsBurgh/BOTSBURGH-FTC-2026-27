package org.firstinspires.ftc.teamcode.subsystems.turret;

public class ShooterCalculator {

    public static double GRAVITY = 386.1; // inches / second^2

    // Hood calibration: measured launch angle -> servo position
    public static double HOOD_MIN_ANGLE_DEG = 25.0;
    public static double HOOD_MAX_ANGLE_DEG = 65.0;
    public static double HOOD_MIN_SERVO = 0.15;
    public static double HOOD_MAX_SERVO = 0.85;

    // Fill these in using your measured flywheel calibration.
    // flywheel ticks/sec = launch speed (in/sec) * slope + intercept
    public static double FLYWHEEL_TICKS_PER_SEC_PER_IN_PER_SEC = 1.0;
    public static double FLYWHEEL_TICKS_PER_SEC_OFFSET = 0.0;

    // Turret encoder calibration. Measure this on your actual turret.
    public static double TURRET_TICKS_PER_RADIAN = 1.0;
    public static int TURRET_ZERO_TICKS = 0;
    public static double TURRET_MIN_ANGLE_DEG = -160.0;
    public static double TURRET_MAX_ANGLE_DEG = 160.0;

    public static class ShotSolution {
        public boolean valid;

        public double distance;
        public double initialLaunchAngle;
        public double initialLaunchSpeed;
        public double flightTime;

        public double radialRobotVelocity;
        public double tangentialRobotVelocity;
        public double compensatedRadialVelocity;
        public double compensatedHorizontalVelocity;

        public double compensatedLaunchAngle;
        public double compensatedLaunchSpeed;
        public double turretOffset;
        public double targetTurretFieldHeading;

        public double hoodServoPosition;
        public double flywheelTicksPerSecond;
        public int turretTargetTicks;
    }

    public static ShotSolution calculate(
            double robotX,
            double robotY,
            double robotHeading,
            double robotVelocityX,
            double robotVelocityY,
            double goalX,
            double goalY,
            double goalHeight,
            double desiredGoalEntryAngleRadians) {

        ShotSolution result = new ShotSolution();
        result.valid = false;

        double dx = goalX - robotX;
        double dy = goalY - robotY;
        double distance = Math.hypot(dx, dy);

        if (distance < 1.0) {
            return result;
        }

        double lineAngle = Math.atan2(dy, dx);
        double robotSpeed = Math.hypot(robotVelocityX, robotVelocityY);
        double robotVelocityAngle = Math.atan2(robotVelocityY, robotVelocityX);

        // Section A: stationary projectile solution.
        // alpha = atan(2*y/x - tan(theta))
        double tanAlpha = (2.0 * goalHeight / distance)
                - Math.tan(desiredGoalEntryAngleRadians);

        double alpha = Math.atan(tanAlpha);
        double cosAlpha = Math.cos(alpha);

        double initialDenominator = 2.0 * cosAlpha * cosAlpha
                * (distance * Math.tan(alpha) - goalHeight);

        if (initialDenominator <= 0.0 || cosAlpha <= 0.0) {
            return result;
        }

        double initialSpeed = Math.sqrt(
                GRAVITY * distance * distance / initialDenominator);

        if (!Double.isFinite(initialSpeed) || initialSpeed <= 0.0) {
            return result;
        }

        double flightTime = distance / (initialSpeed * cosAlpha);

        if (!Double.isFinite(flightTime) || flightTime <= 0.0) {
            return result;
        }

        // Section B: resolve robot velocity relative to the goal line.
        double relativeVelocityAngle = robotVelocityAngle - lineAngle;

        // Positive radial velocity is defined away from the goal,
        // matching the sign convention in the supplied document.
        double radialVelocity = -Math.cos(relativeVelocityAngle) * robotSpeed;
        double tangentialVelocity = Math.sin(relativeVelocityAngle) * robotSpeed;

        double compensatedRadialVelocity =
                (distance / flightTime) + radialVelocity;

        double compensatedHorizontalVelocity = Math.hypot(
                compensatedRadialVelocity, tangentialVelocity);

        if (compensatedRadialVelocity <= 0.0
                || compensatedHorizontalVelocity <= 0.0) {
            return result;
        }

        double verticalVelocity = initialSpeed * Math.sin(alpha);

        // atan2 is used instead of atan so the quadrant is handled correctly.
        double compensatedAngle = Math.atan2(
                verticalVelocity, compensatedHorizontalVelocity);

        compensatedAngle = clamp(
                compensatedAngle,
                Math.toRadians(HOOD_MIN_ANGLE_DEG),
                Math.toRadians(HOOD_MAX_ANGLE_DEG));

        double newHorizontalDistance =
                compensatedHorizontalVelocity * flightTime;

        double compensatedCos = Math.cos(compensatedAngle);
        double speedDenominator = 2.0 * compensatedCos * compensatedCos
                * (newHorizontalDistance * Math.tan(compensatedAngle)
                - goalHeight);

        if (speedDenominator <= 0.0 || compensatedCos <= 0.0) {
            return result;
        }

        double compensatedSpeed = Math.sqrt(
                GRAVITY * newHorizontalDistance * newHorizontalDistance
                        / speedDenominator);

        if (!Double.isFinite(compensatedSpeed)
                || compensatedSpeed <= 0.0) {
            return result;
        }

        // Turret offset from the direct robot-to-goal line.
        double turretOffset = Math.atan2(
                tangentialVelocity, compensatedRadialVelocity);

        double targetTurretFieldHeading = lineAngle + turretOffset;
        double targetTurretRelativeHeading =
                wrapAngle(targetTurretFieldHeading - robotHeading);

        double turretAngleDegrees = Math.toDegrees(targetTurretRelativeHeading);
        turretAngleDegrees = clamp(
                turretAngleDegrees,
                TURRET_MIN_ANGLE_DEG,
                TURRET_MAX_ANGLE_DEG);

        double hoodAngleDegrees = Math.toDegrees(compensatedAngle);
        double hoodServoPosition = map(
                hoodAngleDegrees,
                HOOD_MIN_ANGLE_DEG,
                HOOD_MAX_ANGLE_DEG,
                HOOD_MIN_SERVO,
                HOOD_MAX_SERVO);

        hoodServoPosition = clamp(hoodServoPosition, 0.0, 1.0);

        double flywheelTicksPerSecond =
                compensatedSpeed * FLYWHEEL_TICKS_PER_SEC_PER_IN_PER_SEC
                        + FLYWHEEL_TICKS_PER_SEC_OFFSET;

        int turretTargetTicks = TURRET_ZERO_TICKS
                + (int) Math.round(
                Math.toRadians(turretAngleDegrees) * TURRET_TICKS_PER_RADIAN);

        result.valid = true;
        result.distance = distance;
        result.initialLaunchAngle = alpha;
        result.initialLaunchSpeed = initialSpeed;
        result.flightTime = flightTime;
        result.radialRobotVelocity = radialVelocity;
        result.tangentialRobotVelocity = tangentialVelocity;
        result.compensatedRadialVelocity = compensatedRadialVelocity;
        result.compensatedHorizontalVelocity = compensatedHorizontalVelocity;
        result.compensatedLaunchAngle = compensatedAngle;
        result.compensatedLaunchSpeed = compensatedSpeed;
        result.turretOffset = turretOffset;
        result.targetTurretFieldHeading = targetTurretFieldHeading;
        result.hoodServoPosition = hoodServoPosition;
        result.flywheelTicksPerSecond = flywheelTicksPerSecond;
        result.turretTargetTicks = turretTargetTicks;

        return result;
    }

    public static double wrapAngle(double angle) {
        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }
        return angle;
    }

    public static double map(
            double value,
            double inputMin,
            double inputMax,
            double outputMin,
            double outputMax) {

        if (inputMax == inputMin) {
            return outputMin;
        }

        return outputMin + (value - inputMin)
                * (outputMax - outputMin) / (inputMax - inputMin);
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
