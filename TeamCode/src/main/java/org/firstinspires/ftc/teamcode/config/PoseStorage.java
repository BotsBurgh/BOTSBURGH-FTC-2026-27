package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

public class PoseStorage {

    private static double turretDeg = Double.NaN;

    public static void saveTurret(double deg) { turretDeg = deg; }
    public static boolean hasTurret() { return !Double.isNaN(turretDeg); }
    public static double consumeTurret() { double d = turretDeg; turretDeg = Double.NaN; return d; }
    private static Pose pose = null;

    public static void save(Pose p) { pose = p; }

    public static boolean has() { return pose != null; }

    public static Pose consume() {
        Pose p = pose;
        pose = null;
        return p;
    }

    public static void clear() { pose = null;
        turretDeg = Double.NaN;}
}
