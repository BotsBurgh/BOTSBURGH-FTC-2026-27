package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

/** Commands shared by all autos. Create one per auto after the Robot exists. */
public class autoHelper {

    private final Robot robot;
    private final long feedMs;

    public autoHelper(Robot robot, long feedMs) {
        this.robot = robot;
        this.feedMs = feedMs;
    }

    // ---------------- Shooting ----------------

    /** Shoot with a velocity trim (ticks/s added to the table value). */
    public Command shootVolley(double trim) {
        return sequential(
                instant(() -> robot.shooter.setTrim(trim)),
                robot.commands.shoot(),
                waitMs(feedMs),
                robot.commands.stopShoot()
        );
    }

    public Command shootVolley() {
        return shootVolley(0);
    }

    // ---------------- Following ----------------

    /** Follow a path at a fraction of max speed (0 to 1). Applies to this path only. */
    public static Command slowFollow(Follower f, Path path, double speed) {
        return lazy(() -> follow(f,
                path.with(Constants.foresightConfig.maxPathSpeed.at(speed))));
    }
    public Command intake() {
        return sequential(
                robot.commands.intake()

        );
    }

    public Command stopIntake() {
        return sequential(
                robot.commands.stopIntake()
        );
    }

    public static Command slowFollow(Follower f, Path path) {
        return slowFollow(f, path, 0.4);
    }
}