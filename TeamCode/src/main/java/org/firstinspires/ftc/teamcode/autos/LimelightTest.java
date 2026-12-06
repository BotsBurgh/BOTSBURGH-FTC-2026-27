package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous(name = "LimelightTest", group = "Autonomous")
public class LimelightTest extends LinearOpMode {

    private Follower follower;
    private Robot robot;
    private HiveDetector hive;

    private static final long FEED_MS = 1250;
    private boolean tipped;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(58.0032, 8.7284, 270);

    private Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(FEED_MS),
                robot.commands.stopShoot()
        );
    }

    // ---------------- Routines ----------------

    private Command uprightRoutine() {
        return sequential(
                shootVolley(0),
                // TODO: upright path
                instant(()->tipped = true)

        );
    }

    private Command tippedRoutine() {
        return sequential(
                // TODO: tipped path
                instant(()->tipped = false)
        );
    }
    public Command autoRoutine() {

        return null;
    }

    // ---------------- OpMode ----------------

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, start);
        follower = robot.follower;
        hive = new HiveDetector(hardwareMap);   // created here, after hardwareMap exists

        // Init loop: look at the hive until START
        while (!isStarted() && !isStopRequested()) {
            hive.update();

            String state = !hive.isConfident() ? "unsure"
                    : (hive.isTipped() ? "TIPPED" : "UPRIGHT");

            // Manual override: gamepad1 dpad left = upright, right = tipped, down = back to camera
            telemetry.addData("Hive", state);
            telemetry.addData("Feature value", "%.1f", hive.getValue());
            telemetry.addData("Votes up / tipped",
                    hive.getUprightVotes() + " / " + hive.getTippedVotes());
            telemetry.update();
        }
        if (isStopRequested()) return;

        hive.latch();
        boolean tipped = hive.isTipped();   // unsure defaults to upright
        hive.stop();

        robot.reapplyStartPose();
        schedule(tipped ? tippedRoutine() : uprightRoutine());

        while (opModeIsActive()) {
            robot.update();
            Scheduler.execute();

            telemetry.addData("Routine", tipped ? "tipped" : "upright");
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            PoseStorage.pose = robot.getPose();
            PoseStorage.hasPose = true;
            telemetry.update();
        }

        PoseStorage.pose = robot.getPose();
        PoseStorage.hasPose = true;
        Scheduler.reset();
        robot.stop();
    }
}