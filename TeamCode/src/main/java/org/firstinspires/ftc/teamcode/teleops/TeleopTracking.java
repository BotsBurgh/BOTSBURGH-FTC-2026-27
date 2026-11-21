package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.FieldEdgeSlowdown;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Tracking teleop: drivetrain + turret tracking ONLY. Intake, transfer, shooter and servos
 * are never commanded here.
 *
 * Controls (gamepad1):
 *   Left Stick / Right Stick X : Field-relative drive / rotation
 *   Left Trigger (> 0.5)       : Slow mode
 *   Options / Back / Start     : Re-zero field heading
 *   Dpad Up                    : Toggle turret tracking (starts ON at play)
 *   Dpad Left / Right          : Trim turret aim
 *   Dpad Down                  : Reset trim
 *   X                          : Re-zero turret here (treat current position as center)
 *
 * Turret must be centered at INIT. Tune everything in TurretConfig via Panels.
 */
@TeleOp(name = "TeleopTracking", group = "Drive")
public class TeleopTracking extends OpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double DEADBAND = 0.05;

    private static final boolean HOLD_ON_RELEASE = false;

    private static final Pose START_POSE = new Pose(7, 3, 0);

    private Robot robot;
    private FieldEdgeSlowdown edgeSlowdown;
    private double edgeScale = 1.0;

    private boolean lastDpadUp, lastDpadLeft, lastDpadRight, lastDpadDown, lastX;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, START_POSE);
        robot.turret.setEnabled(false); // nothing moves during init
        edgeSlowdown = new FieldEdgeSlowdown();
        telemetry.setMsTransmissionInterval(100);
        telemetry.addData("Status", "Initialized - center the turret before play");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.update();
        robot.zeroHeading();
        robot.turret.setEnabled(true);
        robot.turret.setTracking(true);
    }

    @Override
    public void loop() {
        handleDrive();
        handleTurretControls();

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
        double scale = (gamepad1.left_trigger > TRIGGER_THRESHOLD ? TeleopConfig.slowModeScale : 1.0)
                * edgeScale;

        robot.driveFieldCentric(
                deadband(-gamepad1.left_stick_y) * scale,
                deadband(-gamepad1.left_stick_x) * scale,
                deadband(-gamepad1.right_stick_x) * scale,
                HOLD_ON_RELEASE);
    }

    private void handleTurretControls() {
        if (gamepad1.dpad_up && !lastDpadUp) robot.turret.toggleTracking();
        if (gamepad1.dpad_left && !lastDpadLeft) robot.turret.adjustTrim(TurretConfig.trimStepDeg);
        if (gamepad1.dpad_right && !lastDpadRight) robot.turret.adjustTrim(-TurretConfig.trimStepDeg);
        if (gamepad1.dpad_down && !lastDpadDown) robot.turret.resetTrim();
        if (gamepad1.x && !lastX) robot.turret.rezero();

        lastDpadUp = gamepad1.dpad_up;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastDpadDown = gamepad1.dpad_down;
        lastX = gamepad1.x;
    }

    // ---------------- Telemetry ----------------

    private void updateTelemetry() {
        Pose pose = robot.getPose();

        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addData("Tracking", robot.turret.isTracking() ? "ON" : "OFF");

        telemetry.addLine("---- Turret ----");
        telemetry.addData("Target (deg)", "%.1f", robot.turret.getTargetAngleDeg());
        telemetry.addData("Angle (deg)", "%.1f", robot.turret.getTurretAngleDeg());
        telemetry.addData("Error (deg)", "%.1f",
                robot.turret.getTargetAngleDeg() - robot.turret.getTurretAngleDeg());
        telemetry.addData("Output", "%.2f", robot.turret.getOutput());
        telemetry.addData("Trim (deg)", "%.1f", robot.turret.getTrimDeg());
        telemetry.addData("Limit (+-deg)", "%.0f", robot.turret.getMaxTurretAngleDeg());

        telemetry.addLine("---- Pose / Goal ----");
        telemetry.addData("Robot X / Y (in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Goal X / Y (in)", "%.1f / %.1f", TurretConfig.targetX, TurretConfig.targetY);

        telemetry.update();
    }

    // ---------------- Helpers ----------------

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }
}