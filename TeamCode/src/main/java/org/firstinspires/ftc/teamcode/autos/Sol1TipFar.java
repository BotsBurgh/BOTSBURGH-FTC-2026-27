package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;
import org.firstinspires.ftc.teamcode.config.PoseStorage;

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

@Autonomous(name = "Sol1TipFar", group = "Autonomous")
public class Sol1TipFar extends LinearOpMode {

    private Follower follower;
    private  Robot robot;
    private static final long FEED_MS =1250;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.8243, 133.8385, 270);
    private final Pose flower = poseFactory.of(47.0766, 117.4035, 90);
    private final Pose flowerControl1 = poseFactory.of(57.9366, 76.4702, 0);
    private final Pose retreatStart = poseFactory.of(47.0766, 117.4035, 90);
    private final Pose retreat = poseFactory.of(46.8935, 109.0843, 90);
    private final Pose shootStart = poseFactory.of(46.8935, 109.0843, 90);
    private final Pose shoot = poseFactory.of(59.6412, 120.5573, 265);
    private final Pose park = poseFactory.of(13.5672, 117.6435, -176.3814);
    private Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(FEED_MS),
                robot.commands.stopShoot()
        );
    }
    private Command intakee() {
        return sequential(
                robot.commands.intake(),   // waits for aim + flywheel at speed, then transfer on
                waitMs(250),
                robot.commands.stopShoot()
        );
    }

    // Autonomous routine

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shootVolley(0.0),
                instant(() -> robot.toggleFlowerArm()),
                robot.commands.intake(),
                follow(follower, flower()),
                waitMs(1500),
                follow(follower, retreat()),
                robot.commands.stopIntake(),
                instant(() -> robot.toggleFlowerArm()),
                follow(follower, shoot()),
                shootVolley(0.0),
                follow(follower, park())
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

    public Path flower() {
        return Paths.curve(start, flowerControl1, flower).linear(start, flower);
    }

    public Path retreat() {
        return Paths.line(retreatStart, retreat).linear(retreatStart, retreat);
    }

    public Path shoot() {
        return Paths.line(shootStart, shoot).linear(shootStart, shoot);
    }

    public Path park() {
        return Paths.line(shoot, park).tangent();
    }
}
