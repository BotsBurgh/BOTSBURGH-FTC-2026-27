package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * Every Ivy command for the robot lives here, so OpModes just schedule them.
 *
 * Needs the shared Scheduler to be reset in init() and executed every loop (after
 * robot.update()).
 */

public class RobotCommands {

    // Give up waiting (and feed anyway) after this long if aim or flywheel never finish
    private static final double SHOOT_TIMEOUT_S = 2.5;

    // Give up on a standalone face-goal turn after this long
    private static final double FACE_GOAL_TIMEOUT_S = 3.0;
    private static final double AIM_TOL_RAD = Math.toRadians(2);
    private static final double AIM_OFFSET = Math.PI;   // Math.PI if the shooter faces the robot's back

    private final Robot robot;
    public double aimError() {
        return robot.shooter.getAimError(robot.getPose(), AIM_OFFSET);
    }


    // While shooting, manual transfer control should be suspended so it isn't overridden
    private boolean shooting = false;
    private long shootStartNs = 0;
    private long faceStartNs = 0;
    private boolean feeding = false;
    /** True once the shoot sequence has passed its aim/speed check and started feeding. */
    public boolean isFeeding() {
        return feeding;
    }
    public RobotCommands(Robot robot) {
        this.robot = robot;

    }

    /** True from the start of the shoot sequence until stopShoot() runs. */
    public boolean isShooting() {
        return shooting;
    }

    // ---------------- Shoot ----------------

    /**
     * Shoot sequence: open stopper+auto-aim the robot at the goal+spin up the shooter
     * (in parallel), then wait until aligned and velocity of flywheel is within deadband and turn on transfer
     */
    public Command shoot() {
        return sequential(
                // 1. Open the servo stopper and start turning the robot toward the goal
                instant(() -> {
                    shooting = true;
                    feeding = false;
                    shootStartNs = System.nanoTime();
                    if (!robot.isStopperOpen()) robot.toggleStopper();
                }),
                // 2. Spin up the shooter (runs while the robot turns)
                instant(() -> robot.setShooter(true)),
                // 3. Wait until aimed + at speed. Also exits on cancel/timeout.
                waitUntil(() -> !shooting
                        || (Math.abs(aimError()) < AIM_TOL_RAD && robot.shooter.atTargetVelocity())
                        || secondsSince(shootStartNs) > SHOOT_TIMEOUT_S),
                // 3b. Let the flywheel settle before feeding
                waitMs(50),
                // 4. Start feeding (skipped if cancelled meanwhile)
                instant(() -> {
                    if (shooting) {
                        feeding = true;
                        robot.setTransfer(1);
                    }
                })
        );
    }
    public Command autoshoot() {
        return sequential(
                // 1. Open the servo stopper and start turning the robot toward the goal
                instant(() -> {
                    shooting = true;
                    feeding = false;
                    shootStartNs = System.nanoTime();
                    if (!robot.isStopperOpen()) robot.toggleStopper();
                    robot.startFaceGoal();
                }),
                // 2. Spin up the shooter (runs while the robot turns)
                instant(() -> robot.setShooter(true)),
                // 3. Wait until aimed + at speed. Also exits on cancel/timeout.
                waitUntil(() -> !shooting
                        || (!robot.isFacingGoal() && robot.shooter.atTargetVelocity())
                        || secondsSince(shootStartNs) > SHOOT_TIMEOUT_S),
                // 3b. Let the flywheel settle before feeding
                waitMs(75),
                // 4. Start feeding (skipped if cancelled meanwhile)
                instant(() -> {
                    if (shooting) {
                        feeding = true;
                        robot.setTransfer(1);
                        robot.setTransfer0(1);
                    }
                })
        );
    }
    /** Stops the shoot sequence: transfer off, shooter off, stopper closed, aim assist off. */
    public Command stopShoot() {
        return instant(() -> {
            shooting = false;
            feeding = false;
            robot.cancelFaceGoal();
            robot.setTransfer(0);
            robot.setShooter(false);
            if (robot.isStopperOpen()) robot.toggleStopper();
        });
    }


    // ---------------- Aim ----------------

    /** Turn the whole robot to face the goal, then finish (or time out). */
    public Command faceGoal() {
        return sequential(
                instant(() -> {
                    faceStartNs = System.nanoTime();
                    robot.startFaceGoal();
                }),
                waitUntil(() -> !robot.isFacingGoal()
                        || secondsSince(faceStartNs) > FACE_GOAL_TIMEOUT_S),
                instant(robot::cancelFaceGoal)
        );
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

    /** Cancels any face-goal turn in progress. */
    public Command cancelFaceGoal() {
        return instant(robot::cancelFaceGoal);
    }

    // ---------------- Helpers ----------------

    private static double secondsSince(long startNs) {
        return (System.nanoTime() - startNs) / 1e9;
    }
}
