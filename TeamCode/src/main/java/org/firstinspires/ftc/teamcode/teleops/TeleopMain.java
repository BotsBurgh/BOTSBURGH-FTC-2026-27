package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;


import org.firstinspires.ftc.teamcode.config.PoseStorage;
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
 *   Dpad Up / Down             : Move the nectar blocker servo (hold to keep moving)
 *
 * While the shoot sequence is running the right stick's rotation is disabled (R3 is a toggle
 * button, not a hold). Press R3 again to stop the sequence and get rotation back. Outside the
 * sequence, moving the right stick cancels a dpad-down aim.
 *
 * Goal position: TurretConfig.targetX / targetY (Pedro inches).
 * Shooter speed: ShooterConfig.targetVelocity (live in Panels).
 */
@TeleOp(name = "TeleMAIN", group = "Drive")
public class TeleopMain extends OpMode {
    public static final Pose RESET_POSE_A = new Pose(12, 130, Math.toRadians(0));     // e.g. corner / wall A
    public static final Pose RESET_POSE_B = new Pose(9, 5, Math.toRadians(180)); // e.g. corner / wall B
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.1;
    private static final double DEADBAND = 0.05;

    // Hold position automatically when the sticks are released
    private static final boolean HOLD_ON_RELEASE = false;

    // Used if you don't carry a pose over from auto
    private static final Pose START_POSE = new Pose(9, 5, Math.toRadians(180));

    private Robot robot;
    private RobotCommands commands;
    private intakeServos intakeServos;

    private boolean lastA, lastB, lastX, lastY, lastOptions, lastCreate;
    private boolean lastR3, lastDpadDown;
    private long lastNectarNs = 0;
    private TelemetryManager panels;
    private static final double AIM_KP = 1.5;
    private boolean lastA2 = false, lastB2 = false;
    private boolean lastReady = false;
    private long lastTelemNs = 0;

    private String side = "idk diddy";
    private String otherside = "idk aswell diddy";
    // in loop()
//    boolean a2 = gamepad2.a;
//    boolean b2 = gamepad2.b;
    @Override
    public void init() {
        Scheduler.reset(); //justclearing
        Pose teleopStart = PoseStorage.hasPose ? PoseStorage.pose : START_POSE;
           // so a later teleop-only run doesn't reuse an old pose
        robot = new Robot(hardwareMap, teleopStart);
        intakeServos = new intakeServos(hardwareMap);
//        commands = robot.commands;   // was: new RobotCommands(robot)
        commands = new RobotCommands(robot);
        telemetry.setMsTransmissionInterval(250); // sends telemetry ever 250 ms
        telemetry.addData("Status", "Initialized");

//        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void start() {
        robot.update();
        robot.useFieldHeading();   // pose from auto is trusted, sideways start is fine
    }

    @Override
    public void loop() {
        handleDrive();
        handleMechanisms();
        handleToggles();

        robot.update();
        Scheduler.execute();
        updateTelemetry();
        boolean ready = commands.isShooting()
                && !robot.isAiming()
                && robot.shooter.atTargetVelocity();

        if (ready && !lastReady) {
//            gamepad1.rumble(250);
//            gamepad2.rumble(250);
        }
        lastReady = ready;
    }

    @Override
    public void stop() {
        Scheduler.reset();
        PoseStorage.hasPose = false;
        robot.stop();
    }

    // ---------------- Input handling ----------------

    private void handleDrive() {
        if (gamepad1.options) {
//            robot.zeroHeading();
        }

        double scale = isSlowMode() ? TeleopConfig.slowModeScale : 1.0;

        // While the shoot sequence is running, the rotation stick is ignored: the robot turns
        // only under the auto-aim, and stays put rotationally once aligned. Pressing R3 again
        // stops the sequence and gives rotation back. Translation is never locked.
        double turn;
        if (commands.isShooting()) {
            double err = commands.aimError();
            turn = Math.max(-1, Math.min(1, AIM_KP * err));   // AIM_KP ~1.5 to start
        } else {
            turn = deadband(-gamepad1.right_stick_x) * scale;
        }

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
        if (gamepad1.x && !lastX){ robot.toggleFlowerArm();intakeServos.setNectarBlockerAuto();};
        if (gamepad1.y && !lastY) robot.toggleShooter();
        if (gamepad1.share && !lastCreate) robot.resetPose(RESET_POSE_A);
        if (gamepad1.options &&!lastOptions) robot.resetPose(RESET_POSE_B);
        // Right stick button: start the shoot sequence (auto-aims), or stop it if running
        if (gamepad1.right_stick_button && !lastR3) {
            schedule(commands.isShooting() ? commands.stopShoot() : commands.shoot());
        }

        // Dpad down: turn the robot to face the goal, or cancel if it's already turning
        if (gamepad1.dpad_down && !lastDpadDown) {
            schedule(robot.isAiming() ? commands.cancelFaceGoal() : commands.faceGoal());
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
        lastOptions = gamepad1.options;
        lastR3 = gamepad1.right_stick_button;
        lastDpadDown = gamepad1.dpad_down;
    }

    // ---------------- Telemetry ----------------

    private void updateTelemetry() {
        Pose p = robot.getPose();
        // ticks/s -> RPM. Set TICKS_PER_REV to your motor's (28 for a bare goBILDA/REV motor, times any gear ratio)
        final double TICKS_PER_REV = 28;
        double vel = robot.shooter.getShooterVel();
        double tgt = robot.shooter.getTargetVel();

//        panels.addData("Target", robot.shooter.getTargetVel());
//        panels.addData("Actual", robot.shooter.getShooterVel());
//        panels.addData("Error", robot.shooter.getTargetVel() - robot.shooter.getShooterVel());
//        panels.update();
        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addLine("---- Shooter ----");
        telemetry.addData("Target (ticks/s)", "%.0f", robot.shooter.getTargetVel());
        telemetry.addData("Velocity (ticks/s)", "%.0f", robot.shooter.getShooterVel());
        telemetry.addData("Error", "%.0f", robot.shooter.getTargetVel() - robot.shooter.getShooterVel());
        telemetry.addData("Distance to goal (in)", "%.1f", distanceToGoal());
        telemetry.addData("x",p.x());
        telemetry.addData("y",p.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
//        telemetry.addData("error (deg)", "%.1f", Math.toDegrees(robot.getAimError()));
        telemetry.addData("side", side);
        telemetry.addData("nectar with no dih",robot.servos.getNectarBlockerPos());

        telemetry.addData("savedPose", PoseStorage.pose);
        long now = System.nanoTime();
        if (now - lastTelemNs > 100_000_000L) {   // 10 Hz
            lastTelemNs = now;
            updateTelemetry();
        }
        telemetry.update();
    }

    // ---------------- Helpers ----------------

    /** Straight-line distance (in) from the robot's pose to the goal. */
    private double distanceToGoal() {
        Pose p = robot.getPose();

        double targetX;
        double targetY;

        if (p.y() > 72) {
            targetX = TurretConfig.target2X;
            targetY = TurretConfig.target2Y;
            side = "bottomLeft";
            if (p.x()>72){
                side = "topLeft";
            }
        } else {
            targetX = TurretConfig.targetX;
            targetY = TurretConfig.targetY;
            side = "bottomRight";
            if (p.x()>72){
                side = "topRight";
            }
        }


        return Math.hypot(targetX - p.x(), targetY - p.y());
    }

    private boolean isSlowMode() {
        return gamepad1.left_trigger > TRIGGER_THRESHOLD;
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }
}