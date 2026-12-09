//
//package org.firstinspires.ftc.teamcode.autos;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import org.firstinspires.ftc.teamcode.config.PoseStorage;
//import org.firstinspires.ftc.teamcode.subsystems.Robot;
//import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector;
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.*;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//
//@Autonomous(name = "LimelightTest", group = "Autonomous")
//public class LimelightTest extends LinearOpMode {
//
//    private Follower follower;
//    private Robot robot;
//    private HiveDetector hive;
//
//    private static final long FEED_MS = 1250;
//
//    private boolean tipped;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//    private final Pose start = poseFactory.of(58.0032, 8.7284, 270);
//
//    private Command shootVolley(double trim) {
//        return sequential(
//                instant(() -> robot.shooter.setTrim(trim)),
//                robot.commands.shoot(),
//                waitMs(FEED_MS),
//                robot.commands.stopShoot()
//        );
//    }
//
//    // ---------------- Routines ----------------
//
//    private Command uprightRoutine() {
//        return sequential(
//                instant(() -> tipped = false)
//                // Add upright path here
//        );
//    }
//
//    private Command tippedRoutine() {
//        return sequential(
//                instant(() -> tipped = true)
//                // Add tipped path here
//        );
//    }
//
//    public Command autoRoutine() {
//        return tipped ? tippedRoutine() : uprightRoutine();
//    }
//
//    // ---------------- OpMode ----------------
//
//    @Override
//    public void runOpMode() {
//
//        Scheduler.reset();
//
//        robot = new Robot(hardwareMap, start);
//        follower = robot.follower;
//
//        hive = new HiveDetector(hardwareMap);
//
//        // Init loop: detect AprilTag 42
//        while (!isStarted() && !isStopRequested()) {
//
//            hive.update();
//
//            if (hive.seesTag()) {
//                telemetry.addLine("TIP");
//            } else {
//                telemetry.addLine("NO TAG");
//            }
//
//            telemetry.addData("Detected Tag 42", hive.seesTag());
//
//            telemetry.update();
//        }
//
//        if (isStopRequested()) {
//            hive.stop();
//            return;
//        }
//
//        // Determine state at START
//        tipped = hive.seesTag();
//
//        hive.stop();
//
//        robot.reapplyStartPose();
//
//        schedule(tipped ? tippedRoutine() : uprightRoutine());
//
//        while (opModeIsActive()) {
//
//            robot.update();
//            Scheduler.execute();
//
//            telemetry.addData("Routine", tipped ? "tipped" : "upright");
//            telemetry.addData("x", follower.pose().x());
//            telemetry.addData("y", follower.pose().y());
//            telemetry.addData("heading", follower.pose().heading());
//
//            if (follower.currentPath() != null) {
//                telemetry.addData(
//                        "Path distance remaining",
//                        follower.distanceToEndpoint()
//                );
//
//                telemetry.addData("Path number", follower.pathIndex());
//            }
//
//            PoseStorage.pose = robot.getPose();
//            PoseStorage.hasPose = true;
//
//            telemetry.update();
//        }
//
//        PoseStorage.pose = robot.getPose();
//        PoseStorage.hasPose = true;
//
//        Scheduler.reset();
//        robot.stop();
//    }
//}
