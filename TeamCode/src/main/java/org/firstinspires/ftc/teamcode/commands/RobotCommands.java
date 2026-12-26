package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Every Ivy command for the robot lives here, so OpModes just schedule them.
 * The Scheduler must be reset in init and executed every loop, after robot.update().
 */
public class RobotCommands {

    private static final double DEFAULT_SHOOT_TIMEOUT_S = 1.2;
    private static final double FACE_GOAL_TIMEOUT_S = 3.0;
    private static final long FEED_DELAY_MS = 30;

    /** Feed anyway if aim or flywheel still aren't ready after this long. Autos may override it. */
    public static double SHOOT_TIMEOUT_S = DEFAULT_SHOOT_TIMEOUT_S;

    private final Robot robot;

    private boolean shooting = false;   // true from prepShoot()/shoot() until stopShoot()
    private boolean feeding = false;    // true once the transfer has started feeding balls
    private long shootStartNs = 0;      // start of the current wait-for-ready (for the timeout)
    private long faceStartNs = 0;

    public RobotCommands(Robot robot) {
        this.robot = robot;
        SHOOT_TIMEOUT_S = DEFAULT_SHOOT_TIMEOUT_S;   // so an auto's override doesn't carry into teleop
    }

    public boolean isShooting() { return shooting; }
    public boolean isFeeding()  { return feeding; }

    // ---------------- Shoot ----------------

    /**
     * Open the stopper, start aiming and spin up the flywheel. Does not wait.
     * Run it in parallel with driving so the flywheel is ready when you arrive.
     */
    public Command prepShoot() {
        return instant(this::beginShooting);
    }

    /**
     * Wait until aimed and the flywheel is at speed (or the timeout passes), then start feeding.
     * Use after prepShoot().
     */
    public Command fire() {
        return sequential(
                instant(() -> shootStartNs = System.nanoTime()),   // timeout counts from now
                waitUntil(this::readyToFeed),
                waitMs(FEED_DELAY_MS),
                instant(this::startFeeding)
        );
    }

    /** Full shoot sequence: prep, then fire. */
    public Command shoot() {
        return sequential(prepShoot(), fire());
    }

    /** Stop everything: feeding, aiming, flywheel, and close the stopper. */
    public Command stopShoot() {
        return instant(() -> {
            shooting = false;
            feeding = false;
            robot.setAiming(false);
            robot.setTransfer(0);
            robot.setShooter(false);
            if (robot.isStopperOpen()) robot.toggleStopper();
        });
    }

    /**
     * Stop feeding but keep the flywheel spinning and the stopper open.
     * For back-to-back volleys in autos. Finish the routine with stopShoot().
     */
    public Command endVolley() {
        return instant(() -> {
            feeding = false;
            robot.setTransfer(0);
        });
    }

    private void beginShooting() {
        shooting = true;
        feeding = false;
        shootStartNs = System.nanoTime();

        if (!robot.isStopperOpen()) robot.toggleStopper();
        robot.setAiming(true);
        robot.setShooter(true);
    }

    private boolean readyToFeed() {
        boolean cancelled = !shooting;
        boolean ready = robot.isAimed() && robot.shooter.atTargetVelocity()&& robot.hood.isSettled(0.25);
        boolean timedOut = secondsSince(shootStartNs) > SHOOT_TIMEOUT_S;
        return cancelled || ready || timedOut;
    }

    private void startFeeding() {
        if (!shooting) return;
        feeding = true;
        robot.setTransfer(1);
    }

    // ---------------- Face goal ----------------

    /** Turn to face the goal, then stop aiming. */
    public Command faceGoal() {
        return sequential(
                instant(() -> { faceStartNs = System.nanoTime(); robot.setAiming(true); }),
                waitUntil(() -> robot.isAimed() || secondsSince(faceStartNs) > FACE_GOAL_TIMEOUT_S),
                instant(() -> robot.setAiming(false))
        );
    }

    public Command cancelFaceGoal() {
        return instant(() -> robot.setAiming(false));
    }

    // ---------------- Intake ----------------

    public Command intake() {
        return instant(() -> {
            robot.setIntake(1);
            robot.setTransfer0(1);
        });
    }

    public Command stopIntake() {
        return instant(() -> {
            robot.setIntake(0);
            robot.setTransfer0(0);
        });
    }

    // ---------------- Helper ----------------

    private static double secondsSince(long startNs) {
        return (System.nanoTime() - startNs) / 1e9;
    }
}