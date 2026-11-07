package org.firstinspires.ftc.teamcode.autos;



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

import org.firstinspires.ftc.teamcode.pedro.Constants;


@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {



    private Follower follower;



    private final PoseFactory poseFactory = PoseFactory.degrees();



    private final Pose start = poseFactory.of(25.75, 7.75, 90);
    private final Pose point1 = poseFactory.of(25.75, 7.75, 180);
    private final Pose point2Start = poseFactory.of(25.75, 7.75, 180);
    private final Pose point2 = poseFactory.of(1.75, 7.75, 180);
    private final Pose point3Start = poseFactory.of(1.75, 7.75, 180);
    private final Pose point3 = poseFactory.of(46.75, 118.75, 90);
    private final Pose point3Control1 = poseFactory.of(40.75, 10.75, 0);
    private final Pose point3Control2 = poseFactory.of(19.75, 106.75, 0);
    private final Pose point4 = poseFactory.of(46.75, 127.75, 90);
    private final Pose point5 = poseFactory.of(46.75, 118.75, 90);
    private final Pose point6 = poseFactory.of(46.75, 118.75, 180);
    private final Pose point7 = poseFactory.of(16.75, 118.75, 180);



    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7())
        );
    }



    @Override
    public void runOpMode() {
        Scheduler.reset();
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



    public Path path1() {
        return Paths.line(start, point1).reverseTangent();
    }



    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }



    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }



    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }



    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }



    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }



    public Path path7() {
        return Paths.line(point6, point7).tangent();
    }
}

