package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

@Autonomous(name = "Sol1TipRed", group = "Autonomous")
public class Sol1TipRed extends LinearOpMode {

    private Follower follower;
    private Robot robot;

    private final PoseFactory poseFactory = PoseFactory.degrees();
//    public Robot(HardwareMap hardwareMap, Pose startPose) {
    private final Pose start = poseFactory.of(58.0032, 8.7284, 90);
    private final Pose shoot1 = poseFactory.of(58.1853, 9.2297, 90);
    private final Pose point2 = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose point2Segment1Start = poseFactory.of(7.1934, 8.3771, 90);
    private final Pose point2Segment1End = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose point2Segment2Start = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose point2Segment2End = poseFactory.of(7.1934, 8.3771, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // Path 1
                follow(follower, shoot1()),

                // Shoot while stationary between paths
                robot.commands.shoot(),

                // Path 2 while intake is running
                parallel(
                        follow(follower, path2()),
                        instant(() -> {
                            robot.setIntake(1);
                            robot.setTransfer0(1);
                        })
                ),

                // Stop intake and shooting
                instant(() -> robot.setIntake(0)), robot.commands.stopShoot()
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot = new Robot(hardwareMap,start);
        follower = Constants.create(hardwareMap);

        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path path2() {
        return Paths.line(shoot1, point2).heading(Interpolator.piecewise().until(0.2955, Interpolator.linear(point2Segment1Start, point2Segment1End)).until(1, Interpolator.linear(point2Segment2Start, point2Segment2End)));
    }
}
