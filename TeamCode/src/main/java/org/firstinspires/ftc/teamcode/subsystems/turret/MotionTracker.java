package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.pedropathing.math.Pose;

public class MotionTracker {

    private Pose pose;

    private double vx;
    private double vy;
    private double omega;

    public void update(Pose currentPose) {
        pose = currentPose;
    }

    public Pose getPose() {
        return pose;
    }

    public double getVx() {
        return vx;
    }

    public double getVy() {
        return vy;
    }

    public double getOmega() {
        return omega;
    }
}