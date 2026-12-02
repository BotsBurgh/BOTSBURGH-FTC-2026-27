package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.util.List;

public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Transfer transfer;
    public final Shooter shooter;
    public final intakeServos servos;
    public final Turret turret;
    public final RobotCommands commands;

    private double headingOffset = 0;
    private boolean shooterActive = false;
    public static final double DRIVER_FORWARD_RAD = Math.toRadians(0);

    private final List<LynxModule> hubs;

    private long lastLoopNs = 0;
    private double loopHz = 0;
    private static final double AIM_KP = 1.5;
    private static final double AIM_DEADBAND = Math.toRadians(1);

    private boolean trackingShot = false;

    public void setTrackShot(boolean on) { trackingShot = on; }

    private static double aimOffset() {
        return Math.toRadians(TurretConfig.faceGoalHeadingOffsetDeg);
    }

    /** Radians to turn (+ = CCW) to point at the live shot angle. */
    public double getAimError() {
        return shooter.getAimError(follower.pose(), aimOffset());
    }

    public Robot(HardwareMap hardwareMap, Pose startPose) {

        hubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(
                hardwareMap,
                () -> follower.pose(),
                () -> follower.velocity().vx,      // in/s, field frame
                () -> follower.velocity().vy,      // in/s, field frame
                () -> follower.velocity().omega);  // rad/s
        servos = new intakeServos(hardwareMap);
        turret = new Turret(hardwareMap, () -> intake.position());

        commands = new RobotCommands(this);
    }

    // ---------------- Lifecycle ----------------

    public void update() {

        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        long now = System.nanoTime();

        if (lastLoopNs != 0) {
            double instHz = 1e9 / (now - lastLoopNs);
            loopHz = loopHz == 0 ? instHz : 0.9 * loopHz + 0.1 * instHz;
        }

        lastLoopNs = now;

        follower.update();
        turret.update(follower.pose());
        shooter.update();
        servos.updateLight(commands.isShooting(), shooter.isUpToSpeed());
    }


    public double getLoopHz() {
        return loopHz;
    }

    public void stop() {
        shooterActive = false;

        intake.stop();
        transfer.stop();
        shooter.stop();
        turret.stop();
    }

    // ---------------- Drive ----------------

    public void zeroHeading() {
        headingOffset = follower.pose().heading() - DRIVER_FORWARD_RAD;  // manual re-zero: "robot faces forward right now"
    }

    public void useFieldHeading() {
        headingOffset = DRIVER_FORWARD_RAD;   // trust the pose, no re-zero
    }

    public double getFieldHeading() {
        return follower.pose().heading() - headingOffset;
    }

    public Pose getPose() {
        return follower.pose();
    }

    // ---------------- Aim ----------------

    public void toggleFaceGoal() {
        turret.toggleFaceGoal();
    }

    public boolean isFacingGoal() {
        return turret.isFacingGoal();
    }

    public void startFaceGoal() {
        turret.startFaceGoal();
    }

    public void cancelFaceGoal() {
        turret.cancelFaceGoal();
    }

    public void driveFieldCentric(
            double forward,
            double lateral,
            double turn,
            boolean holdOnRelease
    ) {

        if (trackingShot) {
            double err = getAimError();
            turn = Math.abs(err) < AIM_DEADBAND ? 0 : Math.max(-1, Math.min(1, AIM_KP * err));
        } else {
            turn = turret.faceGoalTurn(follower.pose(), turn);
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                turn,
                getFieldHeading()
        );

        if (holdOnRelease) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
    }
    public void resetPose(Pose pose) {
        cancelFaceGoal();
        setTrackShot(false);
        follower.setPose(pose);
        useFieldHeading();
    }

    // ---------------- Transfer / Intake ----------------

    public void setTransfer(int dir) {
        if (dir > 0) transfer.forward();
        else if (dir < 0) transfer.reverse();
        else transfer.stop();
    }

    public void setIntake(int dir) {
        if (dir > 0) intake.forward();
        else if (dir < 0) intake.reverse();
        else intake.stop();
    }

    public void setTransfer0(int dir) {
        if (dir > 0) transfer.transfer0forward();
        else if (dir < 0) transfer.transfer0reverse();
        else transfer.stop();
    }

    public void setTransfer1(int dir) {
        if (dir > 0) transfer.transfer1forward();
        else if (dir < 0) transfer.transfer1reverse();
        else transfer.stop();
    }

    // ---------------- Servos ----------------

    public void toggleStopper() {
        servos.toggleStopper();
    }

    public void toggleNectarBlocker() {
        servos.toggleNectarBlocker();
    }

    public void toggleFlowerArm() {
        servos.toggleFlowerArm();
    }

    public void nudgeNectarBlocker(double delta) {
        servos.nudgeNectarBlocker(delta);
    }

    public double getNectarBlockerPos() {
        return servos.getNectarBlockerPos();
    }

    public boolean isStopperOpen() {
        return servos.isStopperOpen();
    }

    public boolean isNectarBlockerOpen() {
        return servos.isNectarBlockerOpen();
    }

    public boolean isFlowerArmOpen() {
        return servos.isFlowerArmOpen();
    }

    // ---------------- Shooter ----------------

    public void toggleShooter() {
        shooterActive = !shooterActive;
        applyShooter();
    }

    public void setShooter(boolean on) {
        shooterActive = on;
        applyShooter();
    }

    public boolean isShooterActive() {
        return shooterActive;
    }

    private void applyShooter() {
        if (shooterActive) {
            shooter.setPower();
        } else {
            shooter.stop();
        }
    }
}