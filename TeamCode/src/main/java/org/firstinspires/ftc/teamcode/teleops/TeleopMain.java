package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Field-centric teleop (Pedro Pathing 3). Aiming turns the whole robot.
 *
 * gamepad1:
 *   Left stick / Right stick X : field-relative drive / rotation
 *   Left trigger (> 0.5)       : slow mode
 *   Left bumper / Left trigger : transfer forward / reverse (trigger > 0.1)
 *   Right bumper / trigger     : intake forward (+ transfer 0) / reverse
 *   A / B / X                  : stopper / nectar blocker / flower arm
 *   Y                          : toggle shooter
 *   R3                         : shoot sequence (press again to stop)
 *   Dpad down                  : face the goal (press again to cancel)
 *   Share / Options            : reset pose A / B
 *
 * gamepad2:
 *   Dpad up / down             : nudge nectar blocker (hold)
 */
@TeleOp(name = "TeleMAIN", group = "Drive")
public class TeleopMain extends OpMode {

    public static final Pose RESET_POSE_A = new Pose(12, 130, Math.toRadians(180));
    public static final Pose RESET_POSE_B = new Pose(9, 5, Math.toRadians(180));
    private static final Pose START_POSE = new Pose(9, 5, Math.toRadians(180)); // used if no pose from auto

    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.1;
    private static final double DEADBAND = 0.05;
    private static final boolean HOLD_ON_RELEASE = false;
    private static final long TELEMETRY_PERIOD_NS = 100_000_000L; // 10 Hz

    private Robot robot;
    private RobotCommands commands;

    private boolean lastA, lastB, lastX, lastY, lastShare, lastOptions;
    private boolean lastR3, lastDpadDown, lastShooting;
    private boolean lastLeft2, lastRight2;
    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private long lastNectarNs = 0;
    private long lastTelemNs = 0;
    private Pose startPose;
    boolean carriedPose = false;

    @Override
    public void init() {
        Scheduler.reset();
        carriedPose = PoseStorage.hasPose;
        startPose = carriedPose ? PoseStorage.pose : RESET_POSE_B;   // no auto pose -> start B
        // do NOT clear hasPose here; auto overwrites it every loop anyway
        robot = new Robot(hardwareMap, startPose);
        commands = robot.commands;
        telemetry.setMsTransmissionInterval(250);
    }

    @Override
    public void init_loop() {
        robot.follower.update();   // keeps the displayed pose live (does not touch the shooter)
        Pose p = robot.getPose();
        boolean poseOk = robot.reapplyStartPose();
        telemetry.addData("Pose set OK", poseOk);
        telemetry.addData("Start source", carriedPose ? "AUTO" : "RESET_POSE_B");
        telemetry.addData("Expected", "%.1f, %.1f, %.1f deg",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        telemetry.addData("Actual", "%.1f, %.1f, %.1f deg",
                p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        robot.reapplyStartPose();   // after the Pinpoint has finished calibrating
        robot.useFieldHeading();    // same drive frame as the reset buttons, always
        robot.update();
    }

    @Override
    public void loop() {
        handleDrive();
        handleMechanisms();
        handleToggles();

        robot.update();
        Scheduler.execute();

        boolean shooting = commands.isShooting();
        if (shooting) {
            // Continuously refresh a short rumble while shooting is active
            if (!gamepad1.isRumbling()) {
                gamepad1.rumble(100);
            }
            if (!gamepad2.isRumbling()) {
                gamepad2.rumble(100);
            }
        } else if (lastShooting) {
            // Immediately cancel any leftover rumble when shooting stops
            gamepad1.stopRumble();
            gamepad2.stopRumble();
        }
        lastShooting = shooting;


        long now = System.nanoTime();
        if (now - lastTelemNs > TELEMETRY_PERIOD_NS) {
            lastTelemNs = now;
            updateTelemetry();
        }
    }

    @Override
    public void stop() {
        Scheduler.reset();
        robot.stop();
    }

    // ---------------- Input ----------------

    private void handleDrive() {
        double scale = gamepad1.left_trigger > TRIGGER_THRESHOLD ? TeleopConfig.slowModeScale : 1.0;

        // While shooting, Robot supplies the turn from the aim controller
        double turn = commands.isShooting() ? 0 : deadband(-gamepad1.right_stick_x) * scale;

        robot.driveFieldCentric(
                deadband(-gamepad1.left_stick_y) * scale,
                deadband(-gamepad1.left_stick_x) * scale,
                turn,
                HOLD_ON_RELEASE);
    }

    private void handleMechanisms() {
        if (!commands.isShooting()) {
            if (gamepad1.left_bumper) robot.setTransfer(1);
            else if (gamepad1.left_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setTransfer(-1);
            else robot.setTransfer(0);
        }

        if (gamepad1.right_bumper) {
            robot.setIntake(1);
            if (!commands.isShooting()) robot.setTransfer0(1);
        } else if (gamepad1.right_trigger > MECHANISM_TRIGGER_THRESHOLD) {
            robot.setIntake(-1);
        } else {
            robot.setIntake(0);
        }
    }

    private void handleToggles() {
        if (gamepad1.a && !lastA) robot.toggleStopper();
        if (gamepad1.b && !lastB) robot.toggleNectarBlocker();
        if (gamepad1.x && !lastX) {
            robot.toggleFlowerArm();
            robot.servos.setNectarBlockerAuto();
        }
        if (gamepad1.y && !lastY) robot.toggleShooter();

        if ((gamepad1.share ||gamepad2.share)&& !lastShare) robot.resetPose(RESET_POSE_A);
        if ((gamepad1.options ||gamepad2.options)&& !lastOptions) robot.resetPose(RESET_POSE_B);

        if (gamepad1.right_stick_button && !lastR3) {
            schedule(commands.isShooting() ? commands.stopShoot() : commands.shoot());
        }

        if (gamepad1.dpad_down && !lastDpadDown) {
            schedule(robot.isAiming() ? commands.cancelFaceGoal() : commands.faceGoal());
        }
        boolean left2 = gamepad2.dpad_left, right2 = gamepad2.dpad_right;

        if (left2 && right2) {
            if (!(lastLeft2 && lastRight2)) {      // both pressed together = clear the trim
                robot.resetAimTrim();
                gamepad2.rumble(200);
            }
        } else {
            if (left2 && !lastLeft2) {             // left = shooter points more to its left (CCW)
                robot.adjustAimTrimDeg(AIM_TRIM_STEP_DEG);
                gamepad2.rumble(60);
            }
            if (right2 && !lastRight2) {           // right = more to its right (CW)
                robot.adjustAimTrimDeg(-AIM_TRIM_STEP_DEG);
                gamepad2.rumble(60);
            }
        }


        // Driver 2: nectar blocker nudge
        long now = System.nanoTime();
        double dt = lastNectarNs == 0 ? 0 : Math.min((now - lastNectarNs) / 1e9, 0.1);
        lastNectarNs = now;
        if (gamepad2.dpad_down) robot.nudgeNectarBlocker(TeleopConfig.nectarRatePerSec * dt);
        else if (gamepad2.dpad_up) robot.nudgeNectarBlocker(-TeleopConfig.nectarRatePerSec * dt);

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastLeft2 = left2;
        lastRight2 = right2;
        lastShare = gamepad1.share;
        lastOptions = gamepad1.options;
        lastR3 = gamepad1.right_stick_button;
        lastDpadDown = gamepad1.dpad_down;
    }

    // ---------------- Telemetry ----------------

    private void updateTelemetry() {
        Pose p = robot.getPose();

        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addData("Shooting", commands.isShooting());
        telemetry.addData("Zone", zoneName(p));
        telemetry.addData("Distance (in)", "%.1f", ShooterConfig.distanceToGoal(p));
        telemetry.addData("Aim error (deg)", "%.1f", Math.toDegrees(robot.aimErrorRad()));
        telemetry.addData("Shooter target", "%.0f", robot.shooter.getTargetVel());
        telemetry.addData("Shooter actual", "%.0f", robot.shooter.getShooterVel());
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg",
                p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Aim trim (deg)", "%.1f", robot.getAimTrimDeg());
        telemetry.update();
    }

    private static String zoneName(Pose p) {
        String yHalf = p.y() > TurretConfig.splitY ? "high-y" : "low-y";
        String xHalf = p.x() > TurretConfig.splitX ? "high-x" : "low-x";
        return yHalf + " / " + xHalf;
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }
}