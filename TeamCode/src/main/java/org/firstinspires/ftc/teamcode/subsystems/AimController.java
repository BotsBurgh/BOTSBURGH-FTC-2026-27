package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

/** Turns the whole robot toward an aim error that someone else computed. */
public class AimController {

    private boolean aiming = false;
    private double errorRad = 0;       // + = turn CCW
    private long onTargetSinceNs = 0;
    private double lastErrorRad = 0;
    private long lastTurnNs = 0;

    public void setAiming(boolean on) {
        aiming = on;
        lastTurnNs = 0;
        resetSettle();
    }
    public boolean isAiming() { return aiming; }

    public void setError(double rad) { errorRad = rad; }
    public double errorRad() { return errorRad; }

    public void updateSettle(long nowNs, double omegaRad) {
        boolean pointed = Math.abs(errorRad) < Math.toRadians(TurretConfig.aimToleranceDeg);
        boolean steady = Math.abs(omegaRad) < Math.toRadians(TurretConfig.aimMaxOmegaDeg);
        if (!(pointed && steady)) resetSettle();
        else if (onTargetSinceNs == 0) onTargetSinceNs = nowNs;
    }

    public void resetSettle() { onTargetSinceNs = 0; }

    public boolean isAimed() {
        return onTargetSinceNs != 0
                && System.nanoTime() - onTargetSinceNs > TurretConfig.aimSettleMs * 1e6;
    }

    /** PD turn power, plus a minimum power to overcome friction. */
    public double turnPower() {
        long now = System.nanoTime();
        double dt = lastTurnNs == 0 ? 0 : (now - lastTurnNs) / 1e9;
        double derivative = (dt > 0 && dt < 0.25) ? (errorRad - lastErrorRad) / dt : 0;
        lastTurnNs = now;
        lastErrorRad = errorRad;

        if (Math.abs(errorRad) < Math.toRadians(TurretConfig.aimToleranceDeg)) return 0;

        double power = TurretConfig.aimKP * errorRad
                + TurretConfig.aimKD * derivative
                + Math.copySign(TurretConfig.aimMinPower, errorRad);
        return Math.max(-TurretConfig.aimMaxTurn, Math.min(TurretConfig.aimMaxTurn, power));
    }
}