package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShooterCalculator;

@TeleOp(name = "Shooter TeleOp", group = "Competition")
public class ShooterTeleOp extends OpMode {

    private Follower follower;

    private DcMotorEx flywheel;
    private DcMotorEx turret;
    private Servo hood;

    // CHANGE THESE to match the names in your Robot Configuration.
    private static final String FLYWHEEL_NAME = "flywheel";
    private static final String TURRET_NAME = "turret";
    private static final String HOOD_NAME = "hood";

    // Enter the goal's field coordinates in inches.
    // These are example values and MUST be changed for your field setup.
    public static double GOAL_X = 144.0;
    public static double GOAL_Y = 144.0;

    // Height of the goal target above the ball's launch point, in inches.
    public static double GOAL_HEIGHT = 30.0;

    // Desired ball angle as it reaches the target, in degrees.
    public static double GOAL_ENTRY_ANGLE_DEG = -20.0;

    private static final double TURRET_POWER = 0.55;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        turret = hardwareMap.get(DcMotorEx.class, TURRET_NAME);
        hood = hardwareMap.get(Servo.class, HOOD_NAME);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(ShooterCalculator.TURRET_ZERO_TICKS);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_POWER);

        telemetry.addLine("Shooter initialized");
        telemetry.addLine("Hold gamepad2 RIGHT BUMPER to aim");
        telemetry.addLine("Hold gamepad2 LEFT BUMPER to spin flywheel");
        telemetry.update();
    }

    @Override
    public void loop() {

        // Pedro Pathing manual drive.
        follower.manual(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );
        follower.update();

        Pose robotPose = follower.pose();
        Velocity robotVelocity = follower.velocity();

        boolean aimEnabled = gamepad2.right_bumper;
        boolean flywheelEnabled = gamepad2.left_bumper;

        ShooterCalculator.ShotSolution shot =
                ShooterCalculator.calculate(
                        robotPose.x(),
                        robotPose.y(),
                        robotPose.heading(),
                        robotVelocity.vx,
                        robotVelocity.vy,
                        GOAL_X,
                        GOAL_Y,
                        GOAL_HEIGHT,
                        Math.toRadians(GOAL_ENTRY_ANGLE_DEG)
                );

        if (aimEnabled && shot.valid) {
            turret.setTargetPosition(shot.turretTargetTicks);
            turret.setPower(TURRET_POWER);
            hood.setPosition(shot.hoodServoPosition);
        } else {
            turret.setPower(0.0);
        }

        if (flywheelEnabled && shot.valid) {
            flywheel.setVelocity(shot.flywheelTicksPerSecond);
        } else {
            flywheel.setVelocity(0.0);
        }

        telemetry.addData("Aim enabled", aimEnabled);
        telemetry.addData("Flywheel enabled", flywheelEnabled);
        telemetry.addData("Shot valid", shot.valid);
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot heading deg",
                Math.toDegrees(robotPose.heading()));
        telemetry.addData("Robot velocity X", robotVelocity.vx);
        telemetry.addData("Robot velocity Y", robotVelocity.vy);

        if (shot.valid) {
            telemetry.addData("Distance", shot.distance);
            telemetry.addData("Flight time", shot.flightTime);
            telemetry.addData("Initial angle deg",
                    Math.toDegrees(shot.initialLaunchAngle));
            telemetry.addData("Initial speed in/s",
                    shot.initialLaunchSpeed);
            telemetry.addData("Radial velocity", shot.radialRobotVelocity);
            telemetry.addData("Tangential velocity",
                    shot.tangentialRobotVelocity);
            telemetry.addData("Compensated angle deg",
                    Math.toDegrees(shot.compensatedLaunchAngle));
            telemetry.addData("Compensated speed in/s",
                    shot.compensatedLaunchSpeed);
            telemetry.addData("Turret offset deg",
                    Math.toDegrees(shot.turretOffset));
            telemetry.addData("Turret target ticks",
                    shot.turretTargetTicks);
            telemetry.addData("Hood servo", shot.hoodServoPosition);
            telemetry.addData("Flywheel ticks/sec",
                    shot.flywheelTicksPerSecond);
        } else {
            telemetry.addLine("No valid ballistic solution - check goal/calibration values");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (flywheel != null) {
            flywheel.setVelocity(0.0);
        }

        if (turret != null) {
            turret.setPower(0.0);
        }
    }
}
