package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TeleopConfig {

    // Flip live in Panels to show the detailed tuning telemetry
    public static boolean tuningMode = false;

    public static double slowModeScale = 0.4;

    // Driver 2 nectar blocker adjust (dpad up/down): servo position change per second held
    public static double nectarRatePerSec = 0.4;

    // ---- Field edge slowdown (Marrow zones) ----
    public static boolean edgeSlowdownEnabled = true;
    public static double fieldSize = 144;        // Pedro field, 0..144 on both axes
    public static double robotWidth = 18;        // inches, SET TO YOUR ROBOT
    public static double robotLength = 18;       // inches
    public static double edgeSlowDistance = 24;  // start slowing when the robot body is this close to a wall
    public static double edgeMinScale = 0.3;     // speed multiplier right at the wall (never fully stops)
}