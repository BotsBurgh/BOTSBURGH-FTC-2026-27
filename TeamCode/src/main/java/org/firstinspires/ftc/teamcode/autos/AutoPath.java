package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends OpMode {

    private Robot robot;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(6.7614, 8.4622, 0);
    private final Pose path1 = poseFactory.of(7.6358, 114.8432, 180);
    private final Pose path1Control1 = poseFactory.of(105.9022, 26.092, 0);
    private final Pose path1Control2 = poseFactory.of(71.2916, 141.0968, 0);

    public Command autoRoutine() {
        return sequential(
                // Drive to path1 with intake running and turret tracking
                parallel(
                        follow(robot.follower, path1()),
                        instant(() -> robot.setIntake(1)),
                        instant(() -> robot.turret.setTracking(true))
                ),

                // Stop intake, spin up shooter, wait for speed, then feed
                instant(() -> robot.setIntake(0)),
                instant(() -> robot.shooter.setPower()),
                waitUntil(() -> robot.shooter.atTargetVelocity()),
                instant(() -> robot.setTransfer(1)),
                waitMs(1500),
                instant(() -> robot.setTransfer(0)),
                instant(() -> robot.shooter.stop())

                // Next leg: follow(robot.follower, path2()), ...
        );
    }

    @Override
    public void init() {
        Scheduler.reset(); // Scheduler is static, so clear leftovers from the last OpMode
        robot = new Robot(hardwareMap, start);
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        robot.update();      // clears bulk cache + updates follower/turret/shooter
        Scheduler.execute();

        telemetry.addData("x", robot.getPose().x());
        telemetry.addData("y", robot.getPose().y());
        telemetry.addData("heading", robot.getPose().heading());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1).linear(start, path1);
    }
}