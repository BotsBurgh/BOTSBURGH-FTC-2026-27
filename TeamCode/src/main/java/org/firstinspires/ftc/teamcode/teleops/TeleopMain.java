package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.subsystems.FieldEdgeSlowdown;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Main field-centric teleop (Pedro Pathing 3) - NO turret tracking.
 * The turret stays disabled here, so it never moves. For tracking see TeleopTracking.
 *
 * Controls (gamepad1):
 *   Left Stick / Right Stick X : Field-relative drive / rotation
 *   Left Trigger (> 0.5)       : Slow mode
 *   Left Bumper / Left Trigger (> 0.1) : Transfer forward / reverse
 *   Right Bumper / Right Trigger       : Intake forward / reverse
 *   Options / Back / Start     : Re-zero field heading
 *   A / B / X                  : Toggle Servo Stopper / Nectar Blocker / Flower Arm
 *   Y                          : Toggle Shooter
 *   Dpad Left                  : SHOOT sequence (press again to stop it)
 *
 * Shoot sequence (Ivy): open servo stopper -> spin up shooter -> wait for speed -> transfer on.
 *
 * Tuning: ShooterConfig is live in Panels. Set TeleopConfig.tuningMode = true
 * for target-vs-actual shooter telemetry.
 */
@TeleOp(name = "TeleopMain", group = "Drive")
public class TeleopMain extends OpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.1;
    private static final double DEADBAND = 0.05;

    // If the shooter never reaches speed, feed anyway after this long
    private static final double SHOOT_SPINUP_TIMEOUT_S = 2.0;

    // Hold position automatically when the sticks are released
    private static final boolean HOLD_ON_RELEASE = false;

    // Used if you don't carry a pose over from auto
    private static final Pose START_POSE = new Pose(7, 6, 0);

    private Robot robot;
    private FieldEdgeSlowdown edgeSlowdown;
    private double edgeScale = 1.0;

    private boolean lastA, lastB, lastX, lastY;
    private boolean lastDpadLeft;

    // Shoot sequence state. While shootActive, manual transfer control is suspended
    // so the sequence isn't overridden each loop.
    private boolean shootActive = false;
    private long shootStartNs = 0;

    @Override
    public void init() {
        Scheduler.reset(); // Scheduler is static: clear leftovers from the last OpMode
        robot = new Robot(hardwareMap, START_POSE);
        robot.turret.setEnabled(false); // no tracking, no turret movement in this teleop
        edgeSlowdown = new FieldEdgeSlowdown();
        telemetry.setMsTransmissionInterval(250); // telemetry is slow; don't send every loop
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
        Scheduler.execute();
        updateTelemetry();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        robot.stop();
    }

    // ---------------- Shoot sequence (Ivy) ----------------

    private Command shootCommand() {
        return sequential(
                // 1. Open the servo stopper
                instant(() -> {
                    shootActive = true;
                    shootStartNs = System.nanoTime();
                    if (!robot.isStopperOpen()) robot.toggleStopper();
                }),
                // 2. Spin up the shooter
                instant(() -> robot.setShooter(true)),
                // 3. Wait for speed (or timeout, or cancel)
                waitUntil(() -> !shootActive
                        || robot.shooter.atTargetVelocity()
                        || (System.nanoTime() - shootStartNs) / 1e9 > SHOOT_SPINUP_TIMEOUT_S), //fancy snancy for 1 billion
                // 4. Transfer on (skipped if cancelled meanwhile)
                instant(() -> {
                    if (shootActive) robot.setTransfer(1);
                })
        );
    }

    private Command stopShootCommand() {
        return instant(() -> {
            shootActive = false;
            robot.setTransfer(0);
            robot.setShooter(false);
            if (robot.isStopperOpen()) robot.toggleStopper();
        });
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
        // Transfer is owned by the shoot sequence while it's active
        if (!shootActive) {
            if (gamepad1.left_bumper) robot.setTransfer(1);
            else if (gamepad1.left_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setTransfer(-1);
            else robot.setTransfer(0);
        }

        if (gamepad1.right_bumper) robot.setIntake(1);
        else if (gamepad1.right_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setIntake(-1);
        else robot.setIntake(0);
    }

    private void handleToggles() {
        if (gamepad1.a && !lastA) robot.toggleStopper();
        if (gamepad1.b && !lastB) robot.toggleNectarBlocker();
        if (gamepad1.x && !lastX) robot.toggleFlowerArm();
        if (gamepad1.y && !lastY) robot.toggleShooter();

        // Dpad left: start the shoot sequence, or stop it if it's already running
        if (gamepad1.dpad_left && !lastDpadLeft) {
            schedule(shootActive ? stopShootCommand() : shootCommand());
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDpadLeft = gamepad1.dpad_left;
    }

    // ---------------- Telemetry ----------------

    private void updateTelemetry() {
        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addData("Shooter", robot.isShooterActive()
                ? (robot.shooter.atTargetVelocity() ? "READY" : "SPINNING UP") : "OFF");
        telemetry.addData("Shoot sequence", shootActive ? "ACTIVE" : "idle");
        telemetry.addLine("---- Shooter ----");
        telemetry.addData("Target (ticks/s)", "%.0f", robot.shooter.getTargetVel());
        telemetry.addData("Velocity (ticks/s)", "%.0f", robot.shooter.getShooterVel());
        telemetry.addData("Error", "%.0f", robot.shooter.getTargetVel() - robot.shooter.getShooterVel());

        if (TeleopConfig.tuningMode) {
            Pose pose = robot.getPose();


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