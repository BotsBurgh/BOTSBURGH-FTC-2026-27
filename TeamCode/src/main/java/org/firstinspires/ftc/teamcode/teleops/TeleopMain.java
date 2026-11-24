package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.FieldEdgeSlowdown;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Main field-centric teleop (Pedro Pathing 3). The turret holds its zero position; aiming is
 * done by turning the whole robot. All Ivy commands live in RobotCommands.
 *
 * Controls (gamepad1):
 *   Left Stick / Right Stick X : Field-relative drive / rotation
 *   Left Trigger (> 0.5)       : Slow mode
 *   Left Bumper / Left Trigger (> 0.1) : Transfer forward / reverse
 *   Right Bumper               : Intake forward + transfer 0
 *   Right Trigger              : Intake reverse
 *   Options / Back / Start     : Re-zero field heading
 *   A / B / X                  : Toggle Servo Stopper / Nectar Blocker / Flower Arm
 *   Y                          : Toggle Shooter
 *   Right Stick Button (R3)    : SHOOT sequence: auto-aim + spin up + feed (press again to stop)
 *   Dpad Down                  : Turn the robot to face the goal (press again to cancel)
 *
 * Controls (gamepad2):
 *   Dpad Up / Down            : Move the nectar blocker servo (hold to keep moving)
 *
 * While the shoot sequence is running the right stick's rotation is disabled (R3 is a toggle
 * button, not a hold). Press R3 again to stop the sequence and get rotation back. Outside the
 * sequence, moving the right stick cancels a dpad-down aim.
 *
 * Goal position: TurretConfig.targetX / targetY (Pedro inches).
 * Tuning: ShooterConfig, TurretConfig and TeleopConfig are live in Panels.
 */
@TeleOp(name = "TeleopMain", group = "Drive")
public class TeleopMain extends OpMode {

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.1;
    private static final double DEADBAND = 0.05;

    // Hold position automatically when the sticks are released
    private static final boolean HOLD_ON_RELEASE = false;

    // Used if you don't carry a pose over from auto
    private static final Pose START_POSE = new Pose(7, 6, 0);

    private Robot robot;
    private RobotCommands commands;
    private FieldEdgeSlowdown edgeSlowdown;
    private double edgeScale = 1.0;

    private boolean lastA, lastB, lastX, lastY;
    private boolean lastR3, lastDpadDown;
    private long lastNectarNs = 0;

    @Override
    public void init() {
        Scheduler.reset(); // Scheduler is static: clear leftovers from the last OpMode
        robot = new Robot(hardwareMap, START_POSE);
        commands = new RobotCommands(robot);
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

    // ---------------- Input handling ----------------

    private void handleDrive() {
        if (gamepad1.options || gamepad1.back || gamepad1.start) {
            robot.zeroHeading();
        }

        edgeScale = edgeSlowdown.getScale(robot.getPose());
        double scale = (isSlowMode() ? TeleopConfig.slowModeScale : 1.0) * edgeScale;

        // While the shoot sequence is running, the rotation stick is ignored: the robot turns
        // only under the auto-aim, and stays put rotationally once aligned. Pressing R3 again
        // stops the sequence and gives rotation back. Translation is never locked.
        double turn = commands.isShooting() ? 0 : deadband(-gamepad1.right_stick_x) * scale;

        robot.driveFieldCentric(
                deadband(-gamepad1.left_stick_y) * scale,
                deadband(-gamepad1.left_stick_x) * scale,
                turn,
                HOLD_ON_RELEASE);
    }

    private void handleMechanisms() {
        // Transfer is owned by the shoot sequence while it's active
        if (!commands.isShooting()) {
            if (gamepad1.left_bumper) robot.setTransfer(1);
            else if (gamepad1.left_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setTransfer(-1);
            else robot.setTransfer(0);
        }

        if (gamepad1.right_bumper) {
            robot.setIntake(1);
            if (!commands.isShooting()) robot.setTransfer0(1); // transfer 0 runs with the intake
        } else if (gamepad1.right_trigger > MECHANISM_TRIGGER_THRESHOLD) {
            robot.setIntake(-1);
        } else {
            robot.setIntake(0);
        }
    }

    private void handleToggles() {
        if (gamepad1.a && !lastA) robot.toggleStopper();
        if (gamepad1.b && !lastB) robot.toggleNectarBlocker();
        if (gamepad1.x && !lastX) robot.toggleFlowerArm();
        if (gamepad1.y && !lastY) robot.toggleShooter();

        // Right stick button: start the shoot sequence (auto-aims), or stop it if running
        if (gamepad1.right_stick_button && !lastR3) {
            schedule(commands.isShooting() ? commands.stopShoot() : commands.shoot());
        }

        // Dpad down: turn the robot to face the goal, or cancel if it's already turning
        if (gamepad1.dpad_down && !lastDpadDown) {
            schedule(robot.isFacingGoal() ? commands.cancelFaceGoal() : commands.faceGoal());
        }

        // Driver 2: dpad up/down moves the nectar blocker servo (hold to keep moving)
        long now = System.nanoTime();
        double dt = lastNectarNs == 0 ? 0 : Math.min((now - lastNectarNs) / 1e9, 0.1);
        lastNectarNs = now;
        if (gamepad2.dpad_up) robot.nudgeNectarBlocker(TeleopConfig.nectarRatePerSec * dt);
        else if (gamepad2.dpad_down) robot.nudgeNectarBlocker(-TeleopConfig.nectarRatePerSec * dt);

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastR3 = gamepad1.right_stick_button;
        lastDpadDown = gamepad1.dpad_down;
    }

    // ---------------- Telemetry ----------------

    private void updateTelemetry() {
        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addData("Shooter", robot.isShooterActive()
                ? (robot.shooter.atTargetVelocity() ? "READY" : "SPINNING UP") : "OFF");
        telemetry.addData("Shoot sequence", commands.isShooting() ? "ACTIVE" : "idle");
        telemetry.addData("Nectar blocker pos", "%.2f", robot.getNectarBlockerPos());
        telemetry.addData("Aim", robot.isFacingGoal()
                ? String.format("TURNING (%.1f deg off)", robot.turret.getFaceErrorDeg()) : "idle");

        telemetry.addLine("---- Shooter ----");
        telemetry.addData("Target (ticks/s)", "%.0f", robot.shooter.getTargetVel());
        telemetry.addData("Velocity (ticks/s)", "%.0f", robot.shooter.getShooterVel());
        telemetry.addData("Error", "%.0f", robot.shooter.getTargetVel() - robot.shooter.getShooterVel());

        if (TeleopConfig.tuningMode) {
            Pose pose = robot.getPose();

            telemetry.addLine("---- Pose ----");
            telemetry.addData("X / Y (in)", "%.1f / %.1f", pose.x(), pose.y());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
            telemetry.addData("Goal X / Y (in)", "%.1f / %.1f", TurretConfig.targetX, TurretConfig.targetY);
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