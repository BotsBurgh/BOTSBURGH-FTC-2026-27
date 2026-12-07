package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.commands.Commands.waitMs;

//import com.qualcomm.robotcore.hardware.Gamepad;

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
    private static final double SHOOT_TIMEOUT_S = 1.2;

    // Give up on a standalone face-goal turn after this long
    private static final double FACE_GOAL_TIMEOUT_S = 3.0;
    private static final double AIM_TOL_RAD = Math.toRadians(2);
    private static final double AIM_OFFSET = Math.PI;   // Math.PI if the shooter faces the robot's back

    private final Robot robot;
//    private final Gamepad gamepad;
    public double aimError() { return robot.aimErrorRad(); }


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
     * (in parallel), then wait until aligned and velocity of flywheel is within deadband and turn on transfer.
     * The light is driven from Robot.update() using isShooting()/isFeeding().
     */
    private static final double VELOCITY_DEADBAND = 1; // Adjust to your units (e.g., RPM)

    public Command shoot() {
        return sequential(
                instant(() -> {
                    shooting = true;
                    feeding = false;
                    shootStartNs = System.nanoTime();
                    if (!robot.isStopperOpen()) robot.toggleStopper();
                    robot.setAiming(true);
                    robot.setShooter(true);
                }),
                waitUntil(() -> !shooting
                        || (robot.isAimed() && isShooterWithinDeadband())
                        || secondsSince(shootStartNs) > SHOOT_TIMEOUT_S),
                waitMs(30),
                instant(() -> {
                    if (shooting) {
                        feeding = true;
                        robot.setTransfer(1);
                    }
                })
        );
    }

    private boolean isShooterWithinDeadband() {
        double currentVel = robot.shooter.getShooterVel(); // Replace with your actual getter
        double targetVel = robot.shooter.getTargetVel(); // Replace with your actual getter
        return Math.abs(targetVel - currentVel) <= VELOCITY_DEADBAND;
    }
    public Command stopShoot() {
        return instant(() -> {
            shooting = false;
            feeding = false;
            robot.setAiming(false);
            robot.setTransfer(0);
            robot.setShooter(false);
//            gamepad1.rumble(0);
            if (robot.isStopperOpen()) robot.toggleStopper();
        });
    }

    public Command faceGoal() {
        return sequential(
                instant(() -> { faceStartNs = System.nanoTime(); robot.setAiming(true); }),
                waitUntil(() -> robot.isAimed() || secondsSince(faceStartNs) > FACE_GOAL_TIMEOUT_S),
                instant(() -> robot.setAiming(false))
        );
    }

    /** Cancels any face-goal turn in progress. */
    public Command cancelFaceGoal() { return instant(() -> robot.setAiming(false)); }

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

    // ---------------- Helpers ----------------

    private static double secondsSince(long startNs) {
        return (System.nanoTime() - startNs) / 1e9;
    }
}