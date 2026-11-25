package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TeleopConfig {

    public static double slowModeScale = 0.4;

    // Driver 2 nectar blocker adjust (dpad up/down): servo position change per second held
    public static double nectarRatePerSec = 0.4;
}