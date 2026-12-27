package org.firstinspires.ftc.teamcode.autos;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector;
import com.pedropathing.api.Paths;
import static com.pedropathing.ivy.commands.Commands.instant;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import static com.pedropathing.ivy.commands.Commands.lazy;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;
import org.firstinspires.ftc.teamcode.teleops.TeleopMain;

@Autonomous(name = "Sol4TipBlue", group = "Autonomous")
public class Sol3TipBlue extends LinearOpMode {

    private Follower follower;
    private Robot robot;
    private autoHelper h;
    private HiveDetector hive;
    private static final double LOOK_SECONDS = 1.5;
    private intakeServos intakeServos;
    private static final long FEED_MS = 1250;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(6.2744, 11.315, 270);
    private final Pose garden = poseFactory.of(6.2744, 8.0838, 270);
    private final Pose shoot2 = poseFactory.of(32.0163, 124.0524, 0);
    private final Pose shoot2Control1 = poseFactory.of(28.0178, 13.7039, 0);
    private final Pose shoot2Control2 = poseFactory.of(40.2443, 79.1386, 0);
    private final Pose shoot2Segment1Heading = poseFactory.of(32.0163, 124.0524, 270);
    private final Pose shoot2Segment2Start = poseFactory.of(32.0163, 124.0524, 270);
    private final Pose shoot2Segment2End = poseFactory.of(32.0163, 124.0524, 90);
    private final Pose shoot2Segment3Heading = poseFactory.of(32.0163, 124.0524, 90);
    private final Pose shoot2Segment4Start = poseFactory.of(32.0163, 124.0524, 90);
    private final Pose shoot2Segment4End = poseFactory.of(32.0163, 124.0524, 0);
    private final Pose flower1Start = poseFactory.of(32.0163, 124.0524, 0);
    private final Pose flower1 = poseFactory.of(46.6723, 124.5758, 90);
    private final Pose flower1Control1 = poseFactory.of(44.1807, 116.8156, 0);
    private final Pose alliance = poseFactory.of(8.1131, 85.3187, -90);
    private final Pose allianceSegment1Heading = poseFactory.of(8.1131, 85.3187, 90);
    private final Pose allianceSegment2Start = poseFactory.of(8.1131, 85.3187, 90);
    private final Pose allianceSegment2End = poseFactory.of(8.1131, 85.3187, 270);
    private final Pose allianceSegment3Heading = poseFactory.of(8.1131, 85.3187, 270);
    private final Pose allianceintake = poseFactory.of(6.7173, 78.1652, 270);
    private final Pose check = poseFactory.of(27.3842, 109.4678, -123.434);
    private final Pose checkSegment1Heading = poseFactory.of(27.3842, 109.4678, 270);
    private final Pose shoot3 = poseFactory.of(31.6674, 7.5025, -180);
    private final Pose shoot3Control1 = poseFactory.of(39.8161, 123.8851, 0);
    private final Pose shoot3Segment1Heading = poseFactory.of(31.6674, 7.5025, -90);
    private final Pose shoot3Segment2Start = poseFactory.of(31.6674, 7.5025, -90);
    private final Pose shoot3Segment2End = poseFactory.of(31.6674, 7.5025, 180);
    private final Pose angleflower2 = poseFactory.of(17.8838, 46.5851, 180);
    private final Pose flower2 = poseFactory.of(14.7432, 46.5851, 180);
    private final Pose shoot4 = poseFactory.of(25.2118, 10.2941, 90);
    private final Pose shoot4Segment1Heading = poseFactory.of(25.2118, 10.2941, 180);
    private final Pose shoot4Segment2Start = poseFactory.of(25.2118, 10.2941, 180);
    private final Pose shoot4Segment2End = poseFactory.of(25.2118, 10.2941, 90);
    private final Pose pushpark = poseFactory.of(7.7642, 91.4254, 90);
    private final Pose pushparkControl1 = poseFactory.of(15.2815, 41.3968, 0);
    private final Pose pushparkSegment2Start = poseFactory.of(7.7642, 91.4254, 99.5965);
    private final Pose pushparkSegment2End = poseFactory.of(7.7642, 91.4254, 90);

    private final Pose startOfFailed = poseFactory.of(27.2115, 109.545, 90);
    private final Pose shoot1failed = poseFactory.of(35.9353, 122.7145, 90);
    private final Pose angleFlower2failed = poseFactory.of(29.5737, 47.1085, 180);
    private final Pose angleFlower2failedSegment1Heading = poseFactory.of(29.5737, 47.1085, 90);
    private final Pose angleFlower2failedSegment2Start = poseFactory.of(29.5737, 47.1085, 90);
    private final Pose angleFlower2failedSegment2End = poseFactory.of(29.5737, 47.1085, 180);
    private final Pose flower2failed = poseFactory.of(18.0583, 46.934, -179.1319);
    private final Pose shoot2failed = poseFactory.of(31.3184, 15.3539, 90);
    private final Pose shoot2failedSegment1Heading = poseFactory.of(31.3184, 15.3539, 180);
    private final Pose shoot2failedSegment2Start = poseFactory.of(31.3184, 15.3539, 180);
    private final Pose shoot2failedSegment2End = poseFactory.of(31.3184, 15.3539, 90);
    private final Pose parkfailed = poseFactory.of(9.6834, 90.7275, 95.1658);
    private final Pose parkfailedControl1 = poseFactory.of(13.7709, 45.5148, 0);

    public Path shoot1failed() {
        return Paths.line(startOfFailed, shoot1failed).constant(shoot1failed);
    }

    public Path angleFlower2failed() {
        return Paths.line(shoot1failed, angleFlower2failed).heading(Interpolator.piecewise().until(0.2469, Interpolator.constant(angleFlower2failedSegment1Heading)).until(1, Interpolator.linear(angleFlower2failedSegment2Start, angleFlower2failedSegment2End)));
    }

    public Path flower2failed() {
        return Paths.line(angleFlower2failed, flower2failed).tangent();
    }

    public Path shoot2failed() {
        return Paths.line(flower2failed, shoot2failed).heading(Interpolator.piecewise().until(0.2654, Interpolator.constant(shoot2failedSegment1Heading)).until(1, Interpolator.linear(shoot2failedSegment2Start, shoot2failedSegment2End)));
    }

    public Path parkfailed() {
        return Paths.curve(shoot2failed, parkfailedControl1, parkfailed).tangent();
    }
    public Path garden() {
        return Paths.line(start, garden).linear(start, garden);
    }

    public Path shoot2() {
        return Paths.curve(garden, shoot2Control1, shoot2Control2, shoot2).heading(Interpolator.piecewise().until(0.0812, Interpolator.constant(shoot2Segment1Heading)).until(0.3052, Interpolator.linear(shoot2Segment2Start, shoot2Segment2End)).until(0.943, Interpolator.constant(shoot2Segment3Heading)).until(1, Interpolator.linear(shoot2Segment4Start, shoot2Segment4End)));
    }

    public Path flower1() {
        return Paths.curve(flower1Start, flower1Control1, flower1).linear(flower1Start, flower1);
    }

    public Path alliance() {
        return Paths.line(flower1, alliance).heading(Interpolator.piecewise().until(0.1071, Interpolator.constant(allianceSegment1Heading)).until(0.3539, Interpolator.linear(allianceSegment2Start, allianceSegment2End)).until(1, Interpolator.constant(allianceSegment3Heading)));
    }

    public Path allianceintake() {
        return Paths.line(alliance, allianceintake).constant(allianceintake);
    }

    public Path check() {
        return Paths.line(allianceintake, check).heading(Interpolator.piecewise().until(0.224, Interpolator.constant(checkSegment1Heading)).until(1, Interpolator.tangent.reverse()));
    }

    public Path shoot3() {
        return Paths.curve(check, shoot3Control1, shoot3).heading(Interpolator.piecewise().until(0.3214, Interpolator.constant(shoot3Segment1Heading)).until(1, Interpolator.linear(shoot3Segment2Start, shoot3Segment2End)));
    }

    public Path angleflower2() {
        return Paths.line(shoot3, angleflower2).constant(angleflower2);
    }

    public Path flower2() {
        return Paths.line(angleflower2, flower2).tangent();
    }

    public Path shoot4() {
        return Paths.line(flower2, shoot4).heading(Interpolator.piecewise().until(0.2403, Interpolator.constant(shoot4Segment1Heading)).until(1, Interpolator.linear(shoot4Segment2Start, shoot4Segment2End)));
    }

    public Path pushpark() {
        return Paths.curve(shoot4, pushparkControl1, pushpark).heading(Interpolator.piecewise().until(0.8019, Interpolator.tangent).until(1, Interpolator.linear(pushparkSegment2Start, pushparkSegment2End)));
    }

    public Command confirmed(){
        return sequential(
                follow(follower, shoot3()),
                h.shootVolley(),
                parallel(follow(follower, angleflower2()),h.intake(), instant(() -> robot.toggleFlowerArm())),
                follow(follower, flower2()),
                waitMs(750),
                follow(follower, shoot4()),
                h.stopIntake(),
                h.shootVolley(),
                instant(() -> robot.toggleFlowerArm()),
                h.slowFollow(follower, pushpark(),0.4)
        );
    }
    public Command failed(){
        return sequential(
                follow(follower, shoot1failed()),
                h.shootVolley(),
                follow(follower, angleFlower2failed()),
                instant(() -> robot.toggleFlowerArm()),
                h.intake(),
                follow(follower, flower2failed()),
                waitMs(500),
                follow(follower, shoot2failed()),
                instant(() -> robot.toggleFlowerArm()),
                h.stopIntake(),
                h.shootVolley(),
                h.slowFollow(follower, parkfailed())
        );
    }



    public Command autoRoutine() {
        return sequential(
                h.shootVolley(),
                h.intake(),
                follow(follower, garden()),
                waitMs(500),
                h.stopIntake(),
                follow(follower, shoot2()),
                h.shootVolley(),
                instant(() -> robot.toggleFlowerArm()),
                h.intake(),
                follow(follower, flower1()),
                waitMs(1000),
                h.shootVolley(),
                h.stopIntake(),
                parallel(follow(follower, alliance()),h.intake(), instant(() -> robot.toggleFlowerArm())),
                follow(follower, allianceintake()),
                waitMs(500),
                h.stopIntake(),
                follow(follower, check()),
                waitMs(200),
                hive.lookFar(LOOK_SECONDS),                                   // stand still and look
                lazy(() -> hive.found() ? failed() : confirmed())             // sees the red far tag -> failed, otherwise confirmed
//
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, start);
        follower = robot.follower;
        h = new autoHelper(robot, FEED_MS);
        hive = new HiveDetector(hardwareMap, HiveDetector.Side.BLUE);
        PoseStorage.clear();



        boolean started = false;

        try {
            waitForStart();
            if (isStopRequested()) return;

            schedule(autoRoutine());
            started = true;

            while (opModeIsActive()) {
                robot.update();
                Scheduler.execute();

                Pose p = robot.getPose();
                PoseStorage.save(p);

                telemetry.addData("x", "%.1f", p.x());
                telemetry.addData("y", "%.1f", p.y());
                telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
                if (follower.currentPath() != null) {
                    telemetry.addData("Path #", follower.pathIndex());
                    telemetry.addData("Dist left", "%.1f", follower.distanceToEndpoint());
                }
                telemetry.update();
            }
        } finally {
            if (started) {
                PoseStorage.save(robot.getPose());   // final pose, even if stopped mid-path
                PoseStorage.saveTurret(robot.turret.getAngleDeg());

            }
            robot.stop();
        }
    }

}