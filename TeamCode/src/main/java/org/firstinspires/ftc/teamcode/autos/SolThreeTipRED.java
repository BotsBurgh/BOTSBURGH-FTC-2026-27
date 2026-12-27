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
import com.pedropathing.paths.interpolator.Interpolator;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeServos;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

@Autonomous(name = "Sol3Tip", group = "Autonomous", preselectTeleOp = "TeleMAIN")
public class SolThreeTipRED extends LinearOpMode {

    private Follower follower;
    private Robot robot;
    private intakeServos intakeServos;
    private static final long FEED_MS = 1000;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.0032, 8.7284, 270);
    private final Pose shoot1 = poseFactory.of(58.1853, 9.2297, 90);
    private final Pose garden = poseFactory.of(12.5, 4.5, 180);
    private final Pose gardenSegment1Start = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose gardenSegment1End = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose gardenSegment2Start = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose gardenSegment2End = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose rotateStart = poseFactory.of(7.1934, 8.3771, 180);
    private final Pose rotate = poseFactory.of(19.0306, 23.6744, 270);
    private final Pose shoot2 = poseFactory.of(57.2738, 122, -270);
    private final Pose shoot2Control1 = poseFactory.of(17.2055, 112.4307, 0);
    private final Pose shoot2Segment2Start = poseFactory.of(57.2738, 124.9279, -152.4153);
    private final Pose shoot2Segment2End = poseFactory.of(57.2738, 124.9279, 90);
    private final Pose anglePart1Start = poseFactory.of(57.2738, 124.9279, 90);
    private final Pose anglePart1 = poseFactory.of(47.9862, 112.1802, 90);
    private final Pose flower = poseFactory.of(48.3504, 125, 90);
    private final Pose slideStart = poseFactory.of(48.3504, 123.5, 90);
    private final Pose slide = poseFactory.of(59.6412, 123.5, 90);

    private final Pose park = poseFactory.of(17.3916, 115.094, -35.5774);
    private final Pose parkControl1 = poseFactory.of(39.4611, 99.3069, 0);


    private final Pose angleFlower2 = poseFactory.of(24.676, 46.4382, -94.7618);
    private final Pose angleFlower2Control1 = poseFactory.of(31.3232, 126.2356, 0);
    private final Pose flower2 = poseFactory.of(19.2127, 46.074, 180);
    private final Pose shoot3 = poseFactory.of(25.7687, 124.3816, 128);
    private final Pose shoot3Control1 = poseFactory.of(17.2321, 111.7039, 0);
    private final Pose shoot3Segment2Start = poseFactory.of(25.7687, 124.3816, 73.7789);
    private final Pose shoot3Segment2End = poseFactory.of(25.7687, 124.3816, 128);
    private final Pose point11Start = poseFactory.of(25.7687, 124.3816, 270);
    private final Pose point11 = poseFactory.of(18, 122, 270);

    // NEW (trip 3): TODO set from the Pedro visualizer. Placeholders = flower2 area.
    private final Pose pickup4Approach = poseFactory.of(24.676, 46.4382, -94.7618);
    private final Pose pickup4ApproachControl1 = poseFactory.of(31.3232, 126.2356, 0);
    private final Pose pickup4 = poseFactory.of(19.2127, 46.074, 180);
    private static final long PICKUP4_DWELL_MS = 750;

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
                robot.commands.intake(), // waits for aim + flywheel at speed, then transfer on
                waitMs(250),
                robot.commands.stopShoot()
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shootVolley(-9),
                robot.commands.intake(),
                instant(()-> intakeServos.setNectarBlockerAuto()),
                follow(follower, garden()),
                follow(follower, rotate()),
                follow(follower, shoot2()),
                shootVolley(-12),


                robot.commands.intake(),
                follow(follower, anglePart1()),
                instant(() -> robot.toggleFlowerArm()),
                follow(follower, flower()),
                waitMs(1200),
                follow(follower, slide()),

                shootVolley(-6),
                robot.commands.stopIntake(),

                follow(follower, angleFlower2()),
// instant(() -> robot.toggleFlowerArm()),
// waitMs(250),
                robot.commands.intake(),

                follow(follower,flower2()),
                waitMs(750),
                follow(follower,flower2BACK()),
                instant(() -> robot.toggleFlowerArm()),
                follow(follower,shoot3()),
                shootVolley(4),

// NEW trip 3: one more pickup, back to shoot3, shoot
                robot.commands.intake(),
                follow(follower, toPickup4()),
                follow(follower, pickup4Sweep()),
                waitMs(PICKUP4_DWELL_MS),
                follow(follower, pickup4ToShoot()),
                shootVolley(4),
                robot.commands.stopIntake(),

                follow(follower, path11()),
                instant(()->intakeServos.toggleNectarBlocker())
// instant(() -> robot.toggleFlowerArm()),
//                instant(() -> PoseStorage.pose = robot.getPose()),
//                instant(() ->PoseStorage.hasPose = true)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, start); // was never created
        follower = robot.follower;
        intakeServos = new intakeServos(hardwareMap);// use Robot's follower, not a second one

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            robot.update(); // runs follower, aim, turret, shooter, light
            Scheduler.execute(); // after robot.update()

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("pose", PoseStorage.pose);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
//            PoseStorage.pose = robot.getPose();
//            PoseStorage.hasPose = true;
            telemetry.update();
        }
//        PoseStorage.pose = robot.getPose();
//        PoseStorage.hasPose = true;
        robot.stop();


    }

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path garden() {
        return Paths.line(shoot1, garden).heading(Interpolator.piecewise().until(0.2955, Interpolator.linear(gardenSegment1Start, gardenSegment1End)).until(1, Interpolator.linear(gardenSegment2Start, gardenSegment2End)));
    }

    public Path rotate() {
        return Paths.line(rotateStart, rotate).linear(rotateStart, rotate);
    }

    public Path shoot2() {
        return Paths.curve(rotate, shoot2Control1, shoot2).heading(Interpolator.piecewise().until(0.9383, Interpolator.tangent.reverse()).until(1, Interpolator.linear(shoot2Segment2Start, shoot2Segment2End)));
    }

    public Path anglePart1() {
        return Paths.line(anglePart1Start, anglePart1).linear(anglePart1Start, anglePart1);
    }

    public Path flower() {
        return Paths.line(anglePart1, flower).tangent();
    }
    public Path slide() {
        return Paths.line(slideStart, slide).linear(slideStart, slide);
    }
    public Path angleFlower2() {
        return Paths.curve(slide, angleFlower2Control1, angleFlower2).tangent();
    }

    public Path flower2() {
        return Paths.line(angleFlower2, flower2).constant(flower2);
    }
    public Path flower2BACK() {
        return Paths.line(flower2, angleFlower2).constant(flower2);
    }


    public Path shoot3() {
        return Paths.curve(angleFlower2, shoot3Control1, shoot3).heading(Interpolator.piecewise().until(0.9091, Interpolator.tangent).until(1, Interpolator.linear(shoot3Segment2Start, shoot3Segment2End)));
    }

    // NEW trip 3 paths
    public Path toPickup4() {
        return Paths.curve(shoot3, pickup4ApproachControl1, pickup4Approach).tangent();
    }

    public Path pickup4Sweep() {
        return Paths.line(pickup4Approach, pickup4).constant(pickup4);
    }

    public Path pickup4ToShoot() {
        return Paths.curve(pickup4, shoot3Control1, shoot3).heading(Interpolator.piecewise().until(0.9091, Interpolator.tangent).until(1, Interpolator.linear(shoot3Segment2Start, shoot3Segment2End)));
    }

    public Path path11() {
        return Paths.line(point11Start, point11).linear(point11Start, point11);
    }
}