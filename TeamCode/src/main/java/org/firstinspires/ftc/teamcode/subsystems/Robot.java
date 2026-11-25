package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.util.List;

/**
 * Robot - single owner of every subsystem and shared robot state.
 * OpModes should only talk to this class.
 */
public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Transfer transfer;
    public final Shooter shooter;
    public final intakeServos servos;
    public final Turret turret;

    // Heading (rad) that counts as "field forward" for the driver
    private double headingOffset = 0;
    private boolean shooterActive = false;

    // Bulk caching + loop rate
    private final List<LynxModule> hubs;
    private long lastLoopNs = 0;
    private double loopHz = 0;

    public Robot(HardwareMap hardwareMap, Pose startPose) {
        // MANUAL bulk caching: one hub read per loop instead of one per sensor call.
        // The cache is cleared once per loop in update().
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        servos = new intakeServos(hardwareMap);
        // Through Bore Encoder is plugged into the intake motor's encoder port
        turret = new Turret(hardwareMap, () -> intake.position());
    }

    // ---------------- Lifecycle ----------------

    public void update() {
        // Must be first: invalidate last loop's cache so this loop reads fresh data once
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        // Loop rate (smoothed)
        long now = System.nanoTime();
        if (lastLoopNs != 0) {
            double instHz = 1e9 / (now - lastLoopNs);
            loopHz = loopHz == 0 ? instHz : 0.9 * loopHz + 0.1 * instHz;
        }
        lastLoopNs = now;

        follower.update();
        turret.update(follower.pose());
        shooter.update();
    }

    public double getLoopHz() {
        return loopHz;
    }

    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
        turret.stop();
    }

    // ---------------- Drive ----------------

    public void zeroHeading() {
        headingOffset = follower.pose().heading();
    }

    public double getFieldHeading() {
        return follower.pose().heading() - headingOffset;
    }

    public Pose getPose() {
        return follower.pose();
    }

    /** Toggle turning the whole robot to face the goal (dpad down). */
    public void toggleFaceGoal() { turret.toggleFaceGoal(); }
    public boolean isFacingGoal() { return turret.isFacingGoal(); }
    public void startFaceGoal() { turret.startFaceGoal(); }
    public void cancelFaceGoal() { turret.cancelFaceGoal(); }

    /**
     * Field-centric drive. While the face-goal assist is on, it replaces the rotation only;
     * if the driver moves the rotation stick it cancels and the driver's input is used.
     */
    public void driveFieldCentric(double forward, double lateral, double turn, boolean holdOnRelease) {
        turn = turret.faceGoalTurn(follower.pose(), turn);
        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, getFieldHeading());
        if (holdOnRelease) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
    }

    // ---------------- Transfer / Intake ----------------

    /** dir: 1 = forward, -1 = reverse, 0 = stop */
    public void setTransfer(int dir) {
        if (dir > 0) transfer.forward();
        else if (dir < 0) transfer.reverse();
        else transfer.stop();
    }

    /** dir: 1 = forward, -1 = reverse, 0 = stop */
    public void setIntake(int dir) {
        if (dir > 0) intake.forward();
        else if (dir < 0) intake.reverse();
        else intake.stop();
    }

    /** Transfer motor 0 only. dir: 1 = forward, -1 = reverse, 0 = stop */
//    public void setTransfer0(int dir) {
//        if (dir > 0) transfer0.forward0();
//        else if (dir < 0) transfer.reverse0();
//        else transfer.stop0();
//    }
//
//    /** Transfer motor 1 only. dir: 1 = forward, -1 = reverse, 0 = stop */
//    public void setTransfer1(int dir) {
//        if (dir > 0) transfer.forward1();
//        else if (dir < 0) transfer.reverse1();
//        else transfer.stop1();
//    }

    // ---------------- Servos ----------------

    public void toggleStopper()       { servos.toggleStopper(); }
    public void toggleNectarBlocker() { servos.toggleNectarBlocker(); }
    public void toggleFlowerArm()     { servos.toggleFlowerArm(); }

    /** Move the nectar blocker servo by delta (position units, 0..1). Clamped in intakeServos. */
    public void nudgeNectarBlocker(double delta) { servos.nudgeNectarBlocker(delta); }
    public double getNectarBlockerPos()          { return servos.getNectarBlockerPos(); }

    public boolean isStopperOpen()       { return servos.isStopperOpen(); }
    public boolean isNectarBlockerOpen() { return servos.isNectarBlockerOpen(); }
    public boolean isFlowerArmOpen()     { return servos.isFlowerArmOpen(); }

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
        if (shooterActive) shooter.setPower();
        else shooter.stop();
    }
}