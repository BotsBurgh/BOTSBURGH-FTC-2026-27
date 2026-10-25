package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends OpMode {

    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose start = p.of(47.5476, 8.7113, 90);
    private final Pose point1 = p.of(9.8419, 8.5717, -179.7878);
    private final Pose point2 = p.of(40.2789, 119.4442, 90);
    private final Pose point3 = p.of(117.4088, 118.3015, -0.8488);
    private final Pose point4 = p.of(117.9801, 18.8897, -89.6707);
    private final Pose point5 = p.of(23.3294, 23.4603, 177.2353);
    private final Pose point6 = p.of(17.0448, 107.0653, 94.2989);

    private Path path1;
    private Path path2;
    private Path path3;
    private Path path4;
    private Path path5;
    private Path path6;

    private int path = 0;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        path1 = Paths.line(start, point1).tangent();
        path2 = Paths.line(point1, point2).linear(point1, point2);
        path3 = Paths.line(point2, point3).tangent();
        path4 = Paths.line(point3, point4).tangent();
        path5 = Paths.line(point4, point5).tangent();
        path6 = Paths.line(point5, point6).tangent();
    }

    @Override
    public void start() {
        follower.follow(path1);
    }

    @Override
    public void loop() {

        follower.update();

        if (follower.atParametricEnd()) {

            path++;

            if (path == 1) {
                follower.follow(path2);
            }
            else if (path == 2) {
                follower.follow(path3);
            }
            else if (path == 3) {
                follower.follow(path4);
            }
            else if (path == 4) {
                follower.follow(path5);
            }
            else if (path == 5) {
                follower.follow(path6);
            }
        }

        telemetry.addData("Path", path + 1);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.update();
    }
}