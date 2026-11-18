package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.config.TeleopConfig;

/**
 * Slows the drive as the robot body approaches a field wall, using Marrow Zones.
 *
 * The robot is a rotating rectangle zone synced to the Pedro pose; each field wall is a thin
 * zone just outside the field. The gap between the robot body and the nearest wall sets the
 * speed multiplier. Needs an accurate pose, so the start pose must be right (Pedro coords,
 * origin at a field corner).
 */
public class FieldEdgeSlowdown {

    private static final double WALL_THICKNESS = 10;

    private final PolygonZone robotZone;
    private final PolygonZone[] walls;

    private double lastDistance = Double.MAX_VALUE;

    public FieldEdgeSlowdown() {
        double f = TeleopConfig.fieldSize;
        double len = f + 2 * WALL_THICKNESS;
        double half = WALL_THICKNESS / 2;

        robotZone = new PolygonZone(TeleopConfig.robotWidth, TeleopConfig.robotLength);
        walls = new PolygonZone[]{
                new PolygonZone(new Point(-half, f / 2), WALL_THICKNESS, len),     // left   (x = 0)
                new PolygonZone(new Point(f + half, f / 2), WALL_THICKNESS, len),  // right  (x = f)
                new PolygonZone(new Point(f / 2, -half), len, WALL_THICKNESS),     // bottom (y = 0)
                new PolygonZone(new Point(f / 2, f + half), len, WALL_THICKNESS)   // top    (y = f)
        };
    }

    /** Speed multiplier in [edgeMinScale, 1]. Call once per loop with the current pose. */
    public double getScale(Pose pose) {
        if (!TeleopConfig.edgeSlowdownEnabled) {
            lastDistance = Double.MAX_VALUE;
            return 1.0;
        }

        robotZone.setPosition(pose.x(), pose.y());
        robotZone.setRotation(pose.heading());

        double nearest = Double.MAX_VALUE;
        for (PolygonZone wall : walls) {
            nearest = Math.min(nearest, robotZone.distanceTo(wall));
        }
        lastDistance = nearest;

        double t = Math.max(0.0, Math.min(1.0, nearest / TeleopConfig.edgeSlowDistance));
        return TeleopConfig.edgeMinScale + (1.0 - TeleopConfig.edgeMinScale) * t;
    }

    /** Gap (in) between the robot body and the nearest wall at the last getScale() call. */
    public double getDistanceToWall() {
        return lastDistance;
    }
}