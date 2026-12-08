
package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector;

@Autonomous(name = "Sol1TipBLUE", group = "Autonomous", preselectTeleOp = "TeleMAIN")
public class Sol1TipFarBlue extends LinearOpMode {

    private Follower follower;
    private Robot robot;
    private HiveDetector hive;

    private intakeServos intakeServos;

    private static final long FEED_MS = 1250;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.0959, 134.5669, 90);

    private final Pose flower = poseFactory.of(46.8935, 129.5, 90);
    private final Pose flowerControl1 = poseFactory.of(52.8362, 99.7066, 0);

    private final Pose shake = poseFactory.of(58, 130, 90);

    private final Pose slideStart = poseFactory.of(46.8935, 124.7458, 90);
    private final Pose slide = poseFactory.of(58.7307, 124.3816, 90);

    private final Pose parkStart = poseFactory.of(58.7307, 124.3816, 90);
    private final Pose park = poseFactory.of(14, 134, 270);
    private final Pose parkControl1 = poseFactory.of(2.3574, 137.4262, 0);


    // ---------------- SHOOTING ----------------

    private Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(FEED_MS),
                robot.commands.stopShoot()
        );
    }


    // ---------------- INTAKE ----------------

    private Command flowerdownWait() {
        return sequential(
                waitMs(150),
                instant(() -> intakeServos.setNectarBlockerAuto())
        );
    }

    private Command intakee() {
        return sequential(
                robot.commands.intake(),
                waitMs(250),
                robot.commands.stopShoot()
        );
    }


    // ---------------- AUTON ROUTINE ----------------

    private Command tippedRoutine() {
        return sequential(
//                waitMs(250),

                shootVolley(-10),

                instant(() -> robot.toggleFlowerArm()),

                flowerdownWait(),

                robot.commands.intake(),

                follow(follower, flower()),

                waitMs(1500),

                follow(follower, slide()),
                instant(() -> robot.toggleFlowerArm()),

                follow(follower, shake()),

                robot.commands.stopIntake(),


                shootVolley(-10),

                follow(follower, park()),
                instant(() -> robot.toggleFlowerArm())

//                instant(() -> PoseStorage.pose = robot.getPose()),

//                instant(() -> PoseStorage.hasPose = true)
        );
    }


    // ---------------- OPMODE ----------------

    @Override
    public void runOpMode() {

        Scheduler.reset();

        robot = new Robot(hardwareMap, start);

        follower = robot.follower;

        intakeServos = new intakeServos(hardwareMap);

        hive = new HiveDetector(hardwareMap, 0,41);
//        HiveDetector.tagId = 43;
//        HiveDetector.pipeline=0;


        // ---------------- WAIT FOR START ----------------

        telemetry.addLine("READY");
        telemetry.addLine("Press START to begin tag detection");
//        telemetry.addData("tag",HiveDetector.getTagger(41));
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            hive.stop();
            return;
        }


        // ---------------- WAIT FOR APRILTAG 42 ----------------

//        telemetry.addLine("WAITING FOR APRILTAG 42");
//        HiveDetector.tagId = 43;
//        HiveDetector.pipeline=0;
        telemetry.update();

        while (opModeIsActive() && !isStopRequested()) {
//            HiveDetector.tagId = 43;
//            HiveDetector.pipeline=0;
            hive.update();

            telemetry.addData(
                    "Limelight",
                    hive.seesTag() ? "TAG 41 DETECTED" : "SEARCHING..."
            );

            telemetry.update();

            if (hive.seesTag()) {
                break;
            }

            idle();
        }


        // ---------------- STOP CHECK ----------------

        if (isStopRequested() || !opModeIsActive()) {
            hive.stop();
            return;
        }


        // ---------------- TAG DETECTED ----------------

        telemetry.addLine("TAG 42 DETECTED!");
        telemetry.addLine("STARTING AUTON");
        telemetry.update();

        hive.stop();


        // ---------------- RUN AUTON ----------------

        schedule(tippedRoutine());

        while (opModeIsActive()) {

            robot.update();

            Scheduler.execute();

            telemetry.addData("Routine", "TIPPED");

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());


            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Path distance remaining",
                        follower.distanceToEndpoint()
                );
                telemetry.addData("pose ",PoseStorage.pose);

                telemetry.addData(
                        "Path number",
                        follower.pathIndex()
                );
                telemetry.addData("pose ",PoseStorage.pose);
            }

            Pose p = robot.getPose();
            if (opModeIsActive() && Math.hypot(p.x(), p.y()) > 1) {
                PoseStorage.pose = p;
            }//            PoseStorage.hasPose = true;

            telemetry.update();
        }


        // ---------------- CLEANUP ----------------

//        PoseStorage.pose = robot.getPose();
//        PoseStorage.hasPose = true;

        robot.stop();
    }


    // ---------------- PATHS ----------------

    public Path flower() {
        return Paths.curve(start, flowerControl1, flower)
                .linear(start, flower);
    }

    public Path slide() {
        return Paths.line(slideStart, slide)
                .linear(slideStart, slide);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park)
                .linear(parkStart, park);
    }

    public Path shake() {
        return Paths.line(slide, shake)
                .linear(slide, shake);
    }

}
