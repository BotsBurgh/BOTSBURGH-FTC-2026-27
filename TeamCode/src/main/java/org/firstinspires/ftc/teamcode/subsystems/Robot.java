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
    private boolean transferOn = false;
    public final RobotCommands commands;
    private double aimErr = 0;
    public static final double DRIVER_FORWARD_RAD = Math.toRadians(0);

    private double headingOffset = 0;
    private final List<LynxModule> hubs;

    private long lastLoopNs = 0;
    private double loopHz = 0;

    // Aim state
    private boolean aiming = false;
    private double lastErr = 0;
    private long lastAimNs = 0;

    public Robot(HardwareMap hardwareMap, Pose startPose) {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap, () -> follower.pose());
        turret = new Turret(hardwareMap);
        servos = new intakeServos(hardwareMap);

        commands = new RobotCommands(this);
    }

    // ---------------- Lifecycle ----------------

    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        long now = System.nanoTime();
        if (lastLoopNs != 0) {
            double instHz = 1e9 / (now - lastLoopNs);
            loopHz = loopHz == 0 ? instHz : 0.9 * loopHz + 0.1 * instHz;
        }
        lastLoopNs = now;

        follower.update();
        if (aiming || shooter.isEnabled()) aimErr = computeAimErr();   // continuous while tracking/shooting
        turret.update();
        shooter.update();
        servos.updateLight(commands.isShooting(), commands.isFeeding(), transferOn);    }

    public double getLoopHz() { return loopHz; }

    public void stop() {
        aiming = false;
        shooter.setEnabled(false);
        intake.stop();
        transfer.stop();
        servos.updateLight(commands.isShooting(), commands.isFeeding(), transferOn);
    }

    // ---------------- Drive ----------------

    public void zeroHeading() {
        headingOffset = follower.pose().heading() - DRIVER_FORWARD_RAD;
    }

    public void useFieldHeading() {
        headingOffset = DRIVER_FORWARD_RAD;
    }

    public double getFieldHeading() {
        return follower.pose().heading() - headingOffset;
    }

    public Pose getPose() { return follower.pose(); }

    public void driveFieldCentric(double forward, double lateral, double turn,
                                  boolean holdOnRelease) {

        if (aiming && Math.abs(turn) > TurretConfig.aimCancelInput) aiming = false; // driver override
        if (aiming) turn = aimTurn();

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, getFieldHeading());

        if (holdOnRelease) ManualDrive.driveOrHold(follower, powers);
        else follower.manual(powers);
    }

    public void resetPose(Pose pose) {
        setAiming(false);
        follower.setPose(pose);
        useFieldHeading();
    }

    // ---------------- Aim ----------------

    public void setAiming(boolean on) { aiming = on; lastAimNs = 0; }
    public boolean isAiming() { return aiming; }

    /** Radians the robot must turn (+ = CCW) so the shooter points at the goal. */
    private double computeAimErr() {
        Pose p = follower.pose();
        double[] z = TurretConfig.zone(p);
        double err = Math.atan2(z[1] - p.y(), z[0] - p.x())
                - p.heading() - Math.toRadians(TurretConfig.shooterOffsetDeg + z[2]);
        return Math.atan2(Math.sin(err), Math.cos(err));
    }

    /** Cached once per loop while aiming or shooting. */
    public double aimErrorRad() { return aimErr; }

    public boolean isAimed() {
        return Math.abs(aimErr) < Math.toRadians(TurretConfig.aimToleranceDeg);
    }

    private double aimTurn() {
        double err = aimErrorRad();
        long now = System.nanoTime();
        double dt = lastAimNs == 0 ? 0 : (now - lastAimNs) / 1e9;
        double d = (dt > 0 && dt < 0.25) ? (err - lastErr) / dt : 0;
        lastAimNs = now;
        lastErr = err;

        if (isAimed()) return 0;
        double out = TurretConfig.aimKP * err + TurretConfig.aimKD * d
                + Math.copySign(TurretConfig.aimMinPower, err);
        return Math.max(-TurretConfig.aimMaxTurn, Math.min(TurretConfig.aimMaxTurn, out));
    }

    // ---------------- Transfer / Intake ----------------

    public void setTransfer(int dir) {
        transferOn = dir != 0;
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
        transferOn = dir != 0;
        if (dir > 0) transfer.transfer0forward();
        else if (dir < 0) transfer.transfer0reverse();
        else transfer.stop();
    }

    public void setTransfer1(int dir) {
        transferOn = dir != 0;
        if (dir > 0) transfer.transfer1forward();
        else if (dir < 0) transfer.transfer1reverse();
        else transfer.stop();
    }
    // ---------------- Servos ----------------

    public void toggleStopper() { servos.toggleStopper(); }
    public void toggleNectarBlocker() { servos.toggleNectarBlocker(); }
    public void toggleFlowerArm() { servos.toggleFlowerArm(); }
    public void nudgeNectarBlocker(double delta) { servos.nudgeNectarBlocker(delta); }
    public double getNectarBlockerPos() { return servos.getNectarBlockerPos(); }
    public boolean isStopperOpen() { return servos.isStopperOpen(); }
    public boolean isNectarBlockerOpen() { return servos.isNectarBlockerOpen(); }
    public boolean isFlowerArmOpen() { return servos.isFlowerArmOpen(); }

    // ---------------- Shooter ----------------

    public void toggleShooter() { shooter.setEnabled(!shooter.isEnabled()); }
    public void setShooter(boolean on) { shooter.setEnabled(on); }
    public boolean isShooterActive() { return shooter.isEnabled(); }
}