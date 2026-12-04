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

@Autonomous(name = "Sol2Tip", group = "Autonomous")
public class Sol2Tip extends LinearOpMode {
    private Robot robot;
    private Follower follower;

    // How long to keep feeding after the robot is aimed and at speed (tune this)
    private static final long FEED_MS =1250;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55, 7.65, 270);
    private final Pose garden = poseFactory.of(8, 4, 180);
    private final Pose gardenSegment1Start = poseFactory.of(9, 0, 180);
    private final Pose gardenSegment1End = poseFactory.of(11, 0, 180);
    private final Pose gardenSegment2Start = poseFactory.of(11, 4, 180);
    private final Pose gardenSegment2End = poseFactory.of(11, 0, 180);
    private final Pose shoot2 = poseFactory.of(26, 123, 131.5);
    private final Pose shoot2Control1 = poseFactory.of(41.51, 104.75, 90);
    private final Pose angleTowardFlower1 = poseFactory.of(48, 112, 93);
    private final Pose flower1 = poseFactory.of(47, 119, 90);
    private final Pose shoot2_2Start = poseFactory.of(46.7114, 121, 90);
    private final Pose shoot2_2 = poseFactory.of(64, 121.832, 90);
    private final Pose push = poseFactory.of(64,126,90);
    private final Pose park = poseFactory.of(17, 116.9151, -173.9085);

    // Spin up, aim, wait until at speed, feed for FEED_MS, then stop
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
    public Command autoRoutine() {
        return sequential(
                shootVolley(-15),
                robot.commands.intake(),

                follow(follower, garden()),

//                robot.commands.stopIntake(),

                // Pre-spin while driving
                instant(() -> robot.setShooter(true)),
                follow(follower, shoot2()),
                robot.commands.stopIntake(),

                shootVolley(10),
                robot.commands.intake(),

                follow(follower, angleTowardFlower1()),

//                robot.commands.intake(),
                instant(() -> robot.toggleFlowerArm()),
                waitMs(250),
                follow(follower, flower1()),
                waitMs(500),
//                robot.commands.stopIntake(),

                instant(() -> robot.setShooter(true)),
                follow(follower, shoot2_2()),
                instant(() -> robot.toggleFlowerArm()),

                waitMs(500),
                follow(follower, push()),
                robot.commands.stopIntake(),
                shootVolley(5),
                robot.commands.intake(),


                follow(follower, park()),
                robot.commands.stopIntake()
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, start);
        follower = robot.follower;

        follower.setPose(start);
        robot.zeroHeading();
        follower.update();      // NOT robot.update(), that would run the shooter in init

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robot.update();          // runs follower, shooter, and aim assist
            Scheduler.execute();
            PoseStorage.pose = robot.getPose();   // keep it fresh in case auto is stopped early
            PoseStorage.hasPose = true;
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Shooter target", robot.shooter.getTargetVel());
            telemetry.addData("Shooter vel", robot.shooter.getShooterVel());
            telemetry.addData("At speed", robot.shooter.atTargetVelocity());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        PoseStorage.pose = robot.getPose();
        PoseStorage.hasPose = true;
        Scheduler.reset();
        robot.stop();
    }

    public Path garden() {
        return Paths.line(start, garden).heading(Interpolator.piecewise()
                .until(0.2955, Interpolator.linear(gardenSegment1Start, gardenSegment1End))
                .until(1, Interpolator.linear(gardenSegment2Start, gardenSegment2End)));
    }

    public Path shoot2() {
        return Paths.curve(garden, shoot2Control1, shoot2).linear(garden, shoot2);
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
    public Path push() {
        return Paths.line(shoot2_2, push).linear(shoot2_2, push);
    }

    public Path park() {
        return Paths.line(shoot2_2, park).tangent();
    }
}