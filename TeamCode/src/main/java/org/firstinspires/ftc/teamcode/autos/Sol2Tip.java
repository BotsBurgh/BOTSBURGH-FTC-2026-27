package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

@Autonomous(name = "Sol2Tip", group = "Autonomous")
public class Sol2Tip extends LinearOpMode {
    private Robot robot;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.0032, 8.7284, 90);
    private final Pose shoot1 = poseFactory.of(58.0032, 9.9582, 90);
    private final Pose garden = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose gardenSegment1Start = poseFactory.of(7.1934, 8.3771, 90);
    private final Pose gardenSegment1End = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose gardenSegment2Start = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose gardenSegment2End = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose shoot2Start = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose shoot2 = poseFactory.of(51.082, 120.1931, 270);
    private final Pose shoot2Control1 = poseFactory.of(31.8624, 112.5827, 0);
    private final Pose angleTowardFlower1 = poseFactory.of(46.8935, 120.7394, 172.5686);
    private final Pose flower1 = poseFactory.of(46.7114, 129.2986, 91.2189);
    private final Pose shoot2_2Start = poseFactory.of(46.7114, 129.2986, 90);
    private final Pose shoot2_2 = poseFactory.of(58.7307, 121.832, 270);
    private final Pose park = poseFactory.of(12.6567, 116.9151, -173.9085);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                robot.commands.shoot(),
                follow(follower, shoot1()),
                robot.commands.stopShoot(),

                robot.commands.intake(),
                follow(follower, garden()),
                robot.commands.stopIntake(),

                robot.commands.shoot(),
                follow(follower, shoot2()),
                robot.commands.stopShoot(),

                follow(follower, angleTowardFlower1()),

                robot.commands.intake(),
                instant(() -> robot.toggleFlowerArm()),
                follow(follower, flower1()),
                robot.commands.stopIntake(),
                instant(() -> robot.toggleFlowerArm()),

                robot.commands.shoot(),
                follow(follower, shoot2_2()),
                robot.commands.stopShoot(),

                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, start);
        follower = robot.follower;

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

    public Path garden() {
        return Paths.line(shoot1, garden).heading(Interpolator.piecewise().until(0.2955, Interpolator.linear(gardenSegment1Start, gardenSegment1End)).until(1, Interpolator.linear(gardenSegment2Start, gardenSegment2End)));
    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2).linear(shoot2Start, shoot2);
    }

    public Path angleTowardFlower1() {
        return Paths.line(shoot2, angleTowardFlower1).tangent();
    }

    public Path flower1() {
        return Paths.line(angleTowardFlower1, flower1).tangent();
    }

    public Path shoot2_2() {
        return Paths.line(shoot2_2Start, shoot2_2).linear(shoot2_2Start, shoot2_2);
    }

    public Path park() {
        return Paths.line(shoot2_2, park).tangent();
    }
}
