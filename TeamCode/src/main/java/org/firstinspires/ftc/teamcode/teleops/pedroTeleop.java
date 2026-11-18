package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.subsystems.FieldEdgeSlowdown;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Field-centric teleop (Pedro Pathing 3).
 *
 * Controls (gamepad1):
 *   Left Stick / Right Stick X : Field-relative drive / rotation
 *   Left Trigger (> 0.5)       : Slow mode
 *   Left Bumper / Left Trigger (> 0.1) : Transfer forward / reverse
 *   Right Bumper / Right Trigger       : Intake forward / reverse
 *   Options / Back / Start     : Re-zero field heading
 *   A / B / X                  : Toggle Servo Stopper / Nectar Blocker / Flower Arm
 *   Y                          : Toggle Shooter
 *   Dpad Up                    : Toggle turret tracking
 *   Dpad Left / Right          : Trim turret aim
 *
 * Tuning: ShooterConfig and TurretConfig are live in Panels. Set TeleopConfig.tuningMode = true
 * for target-vs-actual telemetry on the shooter and turret.
 */
@TeleOp(name = "pedrofieldCentric", group = "Drive")
public class pedroTeleop extends OpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.1;
    private static final double DEADBAND = 0.05;

    // Hold position automatically when the sticks are released
    private static final boolean HOLD_ON_RELEASE = false;

    // Used if you don't carry a pose over from auto
    private static final Pose START_POSE = new Pose(7, 3, 0);

    private Robot robot;
    private FieldEdgeSlowdown edgeSlowdown;
    private double edgeScale = 1.0;

    private boolean lastA, lastB, lastX, lastY;
    private boolean lastDpadUp, lastDpadLeft, lastDpadRight;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, START_POSE);
        edgeSlowdown = new FieldEdgeSlowdown();
        telemetry.setMsTransmissionInterval(100); // telemetry is slow; don't send every loop
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.update();
        robot.zeroHeading();
    }

    @Override
    public void loop() {
        handleDrive();
        handleMechanisms();
        handleToggles();

        robot.update();
        updateTelemetry();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    // ---------------- Input handling ----------------

    private void handleDrive() {
        if (gamepad1.options || gamepad1.back || gamepad1.start) {
            robot.zeroHeading();
        }

        edgeScale = edgeSlowdown.getScale(robot.getPose());
        double scale = (isSlowMode() ? TeleopConfig.slowModeScale : 1.0) * edgeScale;

        robot.driveFieldCentric(
                deadband(-gamepad1.left_stick_y) * scale,
                deadband(-gamepad1.left_stick_x) * scale,
                deadband(-gamepad1.right_stick_x) * scale,
                HOLD_ON_RELEASE);
    }

    private void handleMechanisms() {
        if (gamepad1.left_bumper) robot.setTransfer(1);
        else if (gamepad1.left_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setTransfer(-1);
        else robot.setTransfer(0);

        if (gamepad1.right_bumper) robot.setIntake(1);
        else if (gamepad1.right_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setIntake(-1);
        else robot.setIntake(0);
    }

    private void handleToggles() {
        if (gamepad1.a && !lastA) robot.toggleStopper();
        if (gamepad1.b && !lastB) robot.toggleNectarBlocker();
        if (gamepad1.x && !lastX) robot.toggleFlowerArm();
        if (gamepad1.y && !lastY) robot.toggleShooter();

        if (gamepad1.dpad_up && !lastDpadUp) robot.turret.toggleTracking();
        if (gamepad1.dpad_left && !lastDpadLeft) robot.turret.adjustTrim(TurretConfig.trimStepDeg);
        if (gamepad1.dpad_right && !lastDpadRight) robot.turret.adjustTrim(-TurretConfig.trimStepDeg);

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
    }

    // ---------------- Telemetry ----------------

    private void updateTelemetry() {
        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addData("Shooter", robot.isShooterActive()
                ? (robot.shooter.atTargetVelocity() ? "READY" : "SPINNING UP") : "OFF");
        telemetry.addData("Turret", robot.turret.isTracking() ? "TRACKING" : "MANUAL");

        if (TeleopConfig.tuningMode) {
            Pose pose = robot.getPose();
            telemetry.addLine("---- Shooter ----");
            telemetry.addData("Target (ticks/s)", "%.0f", robot.shooter.getTargetVel());
            telemetry.addData("Velocity (ticks/s)", "%.0f", robot.shooter.getShooterVel());
            telemetry.addData("Error", "%.0f", robot.shooter.getTargetVel() - robot.shooter.getShooterVel());

            telemetry.addLine("---- Turret ----");
            telemetry.addData("Target (deg)", "%.1f", robot.turret.getTargetAngleDeg());
            telemetry.addData("Angle (deg)", "%.1f", robot.turret.getTurretAngleDeg());
            telemetry.addData("Error (deg)", "%.1f",
                    robot.turret.getTargetAngleDeg() - robot.turret.getTurretAngleDeg());
            telemetry.addData("Output", "%.2f", robot.turret.getOutput());
            telemetry.addData("Trim (deg)", "%.1f", robot.turret.getTrimDeg());

            telemetry.addLine("---- Pose ----");
            telemetry.addData("X / Y (in)", "%.1f / %.1f", pose.x(), pose.y());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(robot.getFieldHeading()));
            telemetry.addData("Wall gap (in) / speed x", "%.1f / %.2f",
                    edgeSlowdown.getDistanceToWall(), edgeScale);
        }

        telemetry.update();
    }

    // ---------------- Helpers ----------------

    private boolean isSlowMode() {
        return gamepad1.left_trigger > TRIGGER_THRESHOLD;
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }
}