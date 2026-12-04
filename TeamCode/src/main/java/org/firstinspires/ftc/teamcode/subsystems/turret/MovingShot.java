//package org.firstinspires.ftc.teamcode.subsystems.turret;
//
//import org.firstinspires.ftc.teamcode.config.ShooterConfig;
//
//public class MovingShot {
//    private double distance, fieldAngle, velocity, flightTime;
//    private boolean valid;
//
//    public void update(double x, double y, double heading,
//                       double vx, double vy, double omega) {
//        double[] goal = ShooterConfig.goalFor(x);
//
//        double delay = ShooterConfig.releaseDelay;
//        double rx = x + vx * delay;
//        double ry = y + vy * delay;
//        double rh = heading + omega * delay;
//
//        double cos = Math.cos(rh), sin = Math.sin(rh);
//        double offX = ShooterConfig.muzzleForward * cos - ShooterConfig.muzzleLeft * sin;
//        double offY = ShooterConfig.muzzleForward * sin + ShooterConfig.muzzleLeft * cos;
//        double mx = rx + offX, my = ry + offY;
//
//        double staticDist = Math.hypot(goal[0] - mx, goal[1] - my);
//        flightTime = ShooterConfig.flightTime(staticDist);
//
//        double mvx = vx - omega * offY;
//        double mvy = vy + omega * offX;
//        double dx = (goal[0] - mvx * flightTime) - mx;
//        double dy = (goal[1] - mvy * flightTime) - my;
//
//        distance = Math.hypot(dx, dy);
//        fieldAngle = Math.atan2(dy, dx);
//        velocity = ShooterConfig.regressionFromDistance(distance);
//
//        valid = Double.isFinite(velocity)
//                && distance >= ShooterConfig.minShotDist
//                && distance <= ShooterConfig.maxShotDist;
//    }
//
//    public boolean isValid() { return valid; }
//    public double getDistance() { return distance; }
//    public double getFieldAngle() { return fieldAngle; }
//    public double getVelocity() { return velocity; }
//    public double getFlightTime() { return flightTime; }
//}