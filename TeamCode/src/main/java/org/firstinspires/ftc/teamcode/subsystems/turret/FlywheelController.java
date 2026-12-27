package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

public class FlywheelController {
    private double filtered = 0;
    private boolean spinningUp = false;

    public double calculate(double velocity, double target, double voltage) {
        filtered = ShooterConfig.filterAlpha * velocity + (1 - ShooterConfig.filterAlpha) * filtered;

        if (target <= 0) { spinningUp = false; return 0; }

        double error = target - filtered;

        if (error > ShooterConfig.spinUpThreshold) spinningUp = true;
        else if (error < ShooterConfig.spinUpThreshold * 0.5) spinningUp = false;

        if (spinningUp) return 1.0;                                  // full power
        if (filtered > target + ShooterConfig.overspeedTolerance) return 0;   // too fast: coast

        double power = ShooterConfig.kS + ShooterConfig.kV * target + ShooterConfig.kP * error;
        if (ShooterConfig.voltageComp) power *= ShooterConfig.nominalVoltage / Math.max(voltage, 9.0);
        return Math.max(0, Math.min(1, power));
    }
}