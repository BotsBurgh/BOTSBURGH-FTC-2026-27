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

@Autonomous(name = "WorldRecordSoloSlide", group = "Autonomous")
public class Slide extends LinearOpMode {

    private Follower follower;
    private  Robot robot;
    private intakeServos intakeServos;
    private static final long FEED_MS =1250;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9.5, 81, 270);
    private final Pose park = poseFactory.of(14, 90, 270);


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
                follow(follower, park())

//                instant(() ->  PoseStorage.pose = robot.getPose()),
//                instant(() ->PoseStorage.hasPose = true)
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
            telemetry.addData("pose", PoseStorage.pose);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            Pose p = robot.getPose();
            if (opModeIsActive() && Math.hypot(p.x(), p.y()) > 1) {
                PoseStorage.pose = p;
            }//            PoseStorage.hasPose = true;
            telemetry.update();
        }
//        PoseStorage.pose = robot.getPose();
//        PoseStorage.hasPose = true;
        robot.stop();



    }



    public Path park() {
        return Paths.line(start, park).linear(start, park);
    }

}
