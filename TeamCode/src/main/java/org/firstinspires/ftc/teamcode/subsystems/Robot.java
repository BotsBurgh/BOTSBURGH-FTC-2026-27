package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

import java.util.List;

public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Transfer transfer;
    public final ShotSolver solver = new ShotSolver();   // must exist before Shooter is built
    public final Shooter shooter;
    public final intakeServos servos;
    public final Turret turret;
    public final RobotCommands commands;

    public static final double DRIVER_FORWARD_RAD = Math.toRadians(0);

    private final Pose startPose;
    private final List<LynxModule> hubs;

    private double headingOffset = 0;
    private boolean transferOn = false;

    private long lastLoopNs = 0;
    private double loopHz = 0;

    // Aim state
    private boolean aiming = false;
    private double aimErr = 0;
    private double lastErr = 0;
    private long lastAimNs = 0;
    private long aimedSinceNs = 0;
    private double aimTrimRad = 0;


    public Robot(HardwareMap hardwareMap, Pose startPose) {
        this.startPose = startPose;

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        follower.update();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap, () -> follower.pose(), solver);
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

        if (aiming || shooter.isEnabled() || ShooterConfig.idleSameAsShoot) {
            refreshSolver();
            aimErr = computeAimErr();

            // Aim counts only once it stays in tolerance and has stopped rotating
            boolean ok = Math.abs(aimErr) < Math.toRadians(TurretConfig.aimToleranceDeg)
                    && Math.abs(follower.velocity().omega)
                    < Math.toRadians(TurretConfig.aimMaxOmegaDeg);
            if (ok) {
                if (aimedSinceNs == 0) aimedSinceNs = now;
            } else {
                aimedSinceNs = 0;
            }
        } else {
            aimedSinceNs = 0;
        }

        turret.update();
        shooter.update();
        servos.updateLight(commands.isShooting(), commands.isFeeding(), transferOn,
                System.nanoTime() < reinitUntilNs);
    }

    /** Re-applies the start pose. Call once at START, after the Pinpoint has finished calibrating. */
//    private final Pose startPose;        // field
// first line of the constructor: this.startPose = startPose;

    /** Sets the start pose and retries (up to ~0.5 s) until the follower actually reports it. */
    public boolean reapplyStartPose() {
        long end = System.nanoTime() + 500_000_000L;
        do {
            follower.setPose(startPose);
            follower.update();
            Pose p = follower.pose();
            if (Math.hypot(p.x() - startPose.x(), p.y() - startPose.y()) < 1.0) return true;
            try { Thread.sleep(10); } catch (InterruptedException e) { return false; }
        } while (System.nanoTime() < end);
        return false;   // never took: caller should show a warning
    }

    public double getLoopHz() { return loopHz; }

    public void stop() {
        aiming = false;
        shooter.halt();
        intake.stop();
        transfer.stop();
        servos.updateLight(false, false, false,false);
    }

    // ---------------- Drive ----------------

    public void zeroHeading() { headingOffset = follower.pose().heading() - DRIVER_FORWARD_RAD; }
    public void useFieldHeading() { headingOffset = DRIVER_FORWARD_RAD; }
    public double getFieldHeading() { return follower.pose().heading() - headingOffset; }
    public Pose getPose() { return follower.pose(); }

    public void driveFieldCentric(double forward, double lateral, double turn,
                                  boolean holdOnRelease) {

        if (aiming && Math.abs(turn) > TurretConfig.aimCancelInput) aiming = false; // driver override
        if (aiming) turn = aimTurn();

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, getFieldHeading());

        if (holdOnRelease) ManualDrive.driveOrHold(follower, powers);
        else follower.manual(powers);
    }

    private long reinitUntilNs = 0;
    private static final double REINIT_FLASH_S = 1.0;

    public void resetPose(Pose pose) {
        setAiming(false);
        follower.setPose(pose);
        useFieldHeading();
        reinitUntilNs = System.nanoTime() + (long) (REINIT_FLASH_S * 1e9);
    }

    // ---------------- Aim ----------------

    public void setAiming(boolean on) {
        aiming = on;
        lastAimNs = 0;
        aimedSinceNs = 0;
        if (on) {
            refreshSolver();
            aimErr = computeAimErr();
        }
    }

    public boolean isAiming() { return aiming; }

    private void refreshSolver() {
        solver.update(follower.pose(), follower.velocity().vx, follower.velocity().vy);
    }

    /** Radians the robot must turn (+ = CCW) so the shooter points at the goal. */
    private double computeAimErr() {
        Pose p = follower.pose();
        double[] z = TurretConfig.zone(p);
        double angle = (ShotSolver.enabled && solver.isValid())
                ? solver.getAimAngle()
                : Math.atan2(z[1] - p.y(), z[0] - p.x());
        double err = angle - p.heading() - Math.toRadians(TurretConfig.shooterOffsetDeg + z[2])
                + aimTrimRad;
        return Math.atan2(Math.sin(err), Math.cos(err));
    }

    /** Cached once per loop while aiming or shooting. */
    public double aimErrorRad() { return aimErr; }

    /** In tolerance and not rotating for at least aimSettleMs. */
    public boolean isAimed() {
        return aimedSinceNs != 0
                && (System.nanoTime() - aimedSinceNs) > TurretConfig.aimSettleMs * 1e6;
    }

    private double aimTurn() {
        double err = aimErrorRad();
        long now = System.nanoTime();
        double dt = lastAimNs == 0 ? 0 : (now - lastAimNs) / 1e9;
        double d = (dt > 0 && dt < 0.25) ? (err - lastErr) / dt : 0;
        lastAimNs = now;
        lastErr = err;

        if (Math.abs(err) < Math.toRadians(TurretConfig.aimToleranceDeg)) return 0;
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

    public void setIntake(int dir) {
        if (dir > 0) intake.forward();
        else if (dir < 0) intake.reverse();
        else intake.stop();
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

    public void toggleShooter() { setShooter(!shooter.isEnabled()); }

    public void setShooter(boolean on) {
        shooter.setEnabled(on);
        aimedSinceNs = 0;
        if (on) {
            refreshSolver();
            aimErr = computeAimErr();
        }
    }
    public void adjustAimTrimDeg(double deg) {
        double limit = Math.toRadians(10);   // cap so a stuck button can't wander off
        aimTrimRad = Math.max(-limit, Math.min(limit, aimTrimRad + Math.toRadians(deg)));
    }

    public void resetAimTrim() { aimTrimRad = 0; }
    public double getAimTrimDeg() { return Math.toDegrees(aimTrimRad); }

    public boolean isShooterActive() { return shooter.isEnabled(); }
}