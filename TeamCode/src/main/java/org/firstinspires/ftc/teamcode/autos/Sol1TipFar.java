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
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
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
    private intakeServos intakeServos;
    private static final long FEED_MS =1250;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.0959, 134.5669, 90);
    private final Pose flower = poseFactory.of(46.8935, 129.5, 90);
    private final Pose flowerControl1 = poseFactory.of(52.8362, 99.7066, 0);
    private final Pose shake = poseFactory.of(58, 128, 90);

    private final Pose slideStart = poseFactory.of(46.8935, 124.7458, 90);
    private final Pose slide = poseFactory.of(58.7307, 124.3816, 90);
    private final Pose parkStart = poseFactory.of(58.7307, 124.3816, 90);
    private final Pose park = poseFactory.of(14, 118.9183, 90);
    private final Pose parkControl1 = poseFactory.of(2.3574, 137.4262, 0);

    private Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(FEED_MS),
                robot.commands.stopShoot()
        );
    }
    private Command flowerdownWait() {
        return sequential(
                waitMs(150),
                instant(()->intakeServos.setNectarBlockerAuto())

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
                shootVolley(-6.0),
                instant(() -> robot.toggleFlowerArm()),
                flowerdownWait(),
                robot.commands.intake(),
                follow(follower, flower()),
                waitMs(1500),
                follow(follower, slide()),
                follow(follower,shake()),
                robot.commands.stopIntake(),
                instant(() -> robot.toggleFlowerArm()),
                shootVolley(-6.0),
                follow(follower, park()),
                instant(() ->  PoseStorage.pose = robot.getPose()),
                instant(() ->PoseStorage.hasPose = true)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, start);   // was never created
        follower = robot.follower;
        intakeServos = new intakeServos(hardwareMap);// use Robot's follower, not a second one

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robot.update();          // runs follower, aim, turret, shooter, light
            Scheduler.execute();
            // after robot.update()

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            PoseStorage.pose = robot.getPose();
            PoseStorage.hasPose = true;
            telemetry.update();
        }

        robot.stop();
        PoseStorage.pose = robot.getPose();
        PoseStorage.hasPose = true;

    }

    public Path flower() {
        return Paths.curve(start, flowerControl1, flower).linear(start, flower);
    }

    public Path slide() {
        return Paths.line(slideStart, slide).linear(slideStart, slide);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }
    public Path shake() {
        return Paths.line(slide, shake).linear(slide, shake);
    }

}
