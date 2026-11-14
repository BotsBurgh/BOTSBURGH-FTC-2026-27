package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;

/**
 * FieldCentricTeleOp - Field-centric mecanum drive using Pedro Pathing 3.
 *
 * Controls (gamepad1):
 *   - Left Stick   : Field-relative translation (up = away from driver)
 *   - Right Stick X: Rotation
 *   - Left Trigger : Slow mode (0.4x)
 *   - Options / Back / Start : Re-zero field heading
 *   - Button A     : Toggle Servo Stopper (servostopper)
 *   - Button B     : Toggle Nectar Blocker (nectarblocker)
 *   - Button X     : Toggle Flower Arm (flowerarm)
 *   - Button Y     : Toggle Shooter ON/OFF
 */
@TeleOp(name = "pedrofieldCentric", group = "Drive")
public class pedroTeleop extends OpMode {

    private static final double SLOW_MODE_SCALE = 0.4;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double DEADBAND = 0.05;

    // Hold position automatically when the sticks are released
    private static final boolean HOLD_ON_RELEASE = false;

    // Used if you don't carry a pose over from auto
    private static final Pose START_POSE = new Pose(0, 0, 0);

    private Follower follower;

    // Heading (rad) that counts as "field forward" for the driver
    private double headingOffset = 0;

    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private intakeServos servos;

    private boolean shooterActive = false;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);
        follower.update();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        servos = new intakeServos(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.update();
        headingOffset = follower.pose().heading();
    }

    @Override
    public void loop() {
        // Re-zero field heading without touching the localizer pose
        if (gamepad1.options || gamepad1.back || gamepad1.start) {
            headingOffset = follower.pose().heading();
        }

        double scale = gamepad1.left_trigger > TRIGGER_THRESHOLD ? SLOW_MODE_SCALE : 1.0;

        double forward = deadband(-gamepad1.left_stick_y) * scale;
        double lateral = deadband(-gamepad1.left_stick_x) * scale;
        double turn = deadband(-gamepad1.right_stick_x) * scale;

        double fieldHeading = follower.pose().heading() - headingOffset;

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, fieldHeading);

        if (HOLD_ON_RELEASE) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }

        follower.update();

        // Transfer Controls
        if (gamepad1.left_bumper) {
            transfer.forward();
        } else if (gamepad1.left_trigger > 0.1) {
            transfer.reverse();
        } else {
            transfer.stop();
        }

        // Intake Controls
        if (gamepad1.right_bumper) {
            intake.forward();
        } else if (gamepad1.right_trigger > 0.1) {
            intake.reverse();
        } else {
            intake.stop();
        }

        // Servo Stopper toggle on A
        if (gamepad1.a && !lastA) {
            servos.toggleStopper();
        }
        lastA = gamepad1.a;

        // Nectar Blocker toggle on B
        if (gamepad1.b && !lastB) {
            servos.toggleNectarBlocker();
        }
        lastB = gamepad1.b;

        // Flower Arm toggle on X
        if (gamepad1.x && !lastX) {
            servos.toggleFlowerArm();
        }
        lastX = gamepad1.x;

        // Shooter toggle on Y
        if (gamepad1.y && !lastY) {
            shooterActive = !shooterActive;
        }
        lastY = gamepad1.y;

        if (shooterActive) {
            shooter.setPower();
        } else {
            shooter.stop();
        }

        // Telemetry
        Pose pose = follower.pose();
        telemetry.addData("X (in)", "%.1f", pose.x());
        telemetry.addData("Y (in)", "%.1f", pose.y());
        telemetry.addData("Field Heading (deg)", "%.1f", Math.toDegrees(fieldHeading));
        telemetry.addData("Slow Mode", scale < 1.0);
        telemetry.addData("Servo Stopper (A)", servos.isStopperOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Nectar Blocker (B)", servos.isNectarBlockerOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Flower Arm (X)", servos.isFlowerArmOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Shooter (Y)", shooterActive ? "ACTIVE" : "STOPPED");
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }
}
