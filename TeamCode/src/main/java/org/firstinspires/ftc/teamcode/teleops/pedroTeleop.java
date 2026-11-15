package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

import java.util.List;

/**
 * FieldCentricTeleOp - Field-centric mecanum drive using Pedro Pathing 3.
 *
 * Controls (gamepad1):
 *   - Left Stick   : Field-relative translation (up = away from driver)
 *   - Right Stick X: Rotation
 *   - Left Trigger : Slow mode (0.4x) when > 0.5, transfer reverse when > 0.1
 *   - Left Bumper  : Transfer forward
 *   - Right Bumper : Intake forward
 *   - Right Trigger: Intake reverse
 *   - Options / Back / Start : Re-zero field heading
 *   - A : Toggle Servo Stopper
 *   - B : Toggle Nectar Blocker
 *   - X : Toggle Flower Arm
 *   - Y : Toggle Shooter ON/OFF
 */
@TeleOp(name = "pedrofieldCentric", group = "Drive")
public class pedroTeleop extends OpMode {

    private static final double SLOW_MODE_SCALE = 0.4;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.1;
    private static final double DEADBAND = 0.05;

    // Hold position automatically when the sticks are released
    private static final boolean HOLD_ON_RELEASE = false;

    // Used if you don't carry a pose over from auto
    private static final Pose START_POSE = new Pose(0, 0, 0);

    private Robot robot;

    private boolean lastA, lastB, lastX, lastY;
    private boolean lastDpadUp, lastDpadLeft, lastDpadRight;

    // --- Lynx bulk-cache flex diagnostics (delete this block + addBulkCacheTelemetry() later) ---
    private List<LynxModule> hubs;
    private long diagLoopCount = 0;
    private long lastDiagNs = 0;
    private double firstReadMs = 0;    // hub round-trip (first read after a cache clear)
    private double cachedReadUs = 0;   // read served from the cache
    private double[] hubVolts, hubAmps;
    // -------------------------------------------------------------------------------------------

    @Override
    public void init() {
        robot = new Robot(hardwareMap, START_POSE);
        hubs = hardwareMap.getAll(LynxModule.class);
        telemetry.setMsTransmissionInterval(100); // telemetry is slow; don't send every loop
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.update();
        robot.zeroHeading();
    }

    @Override
    public void loop() {
        handleDrive();
        handleMechanisms();
        handleToggles();

        robot.update();
        updateTelemetry();
    }

    @Override
    public void stop() {
        robot.stop();
    }

    // ---------------- Input handling ----------------

    private void handleDrive() {
        if (gamepad1.options || gamepad1.back || gamepad1.start) {
            robot.zeroHeading();
        }

        double scale = isSlowMode() ? SLOW_MODE_SCALE : 1.0;

        robot.driveFieldCentric(
                deadband(-gamepad1.left_stick_y) * scale,
                deadband(-gamepad1.left_stick_x) * scale,
                deadband(-gamepad1.right_stick_x) * scale,
                HOLD_ON_RELEASE);
    }

    private void handleMechanisms() {
        if (gamepad1.left_bumper) robot.setTransfer(1);
        else if (gamepad1.left_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setTransfer(-1);
        else robot.setTransfer(0);

        if (gamepad1.right_bumper) robot.setIntake(1);
        else if (gamepad1.right_trigger > MECHANISM_TRIGGER_THRESHOLD) robot.setIntake(-1);
        else robot.setIntake(0);
    }

    private void handleToggles() {
        if (gamepad1.a && !lastA) robot.toggleStopper();
        if (gamepad1.b && !lastB) robot.toggleNectarBlocker();
        if (gamepad1.x && !lastX) robot.toggleFlowerArm();
        if (gamepad1.y && !lastY) robot.toggleShooter();

        // Turret: dpad up toggles tracking, left/right trims the aim
        if (gamepad1.dpad_up && !lastDpadUp) robot.turret.toggleTracking();
        if (gamepad1.dpad_left && !lastDpadLeft) robot.turret.adjustTrim(TurretConfig.trimStepDeg);
        if (gamepad1.dpad_right && !lastDpadRight) robot.turret.adjustTrim(-TurretConfig.trimStepDeg);

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
    }

    private void updateTelemetry() {
        Pose pose = robot.getPose();
        telemetry.addData("Loop Hz", "%.0f", robot.getLoopHz());
        telemetry.addData("X (in)", "%.1f", pose.x());
        telemetry.addData("Y (in)", "%.1f", pose.y());
        telemetry.addData("Field Heading (deg)", "%.1f", Math.toDegrees(robot.getFieldHeading()));
        telemetry.addData("Slow Mode", isSlowMode());
        telemetry.addData("Servo Stopper (A)", robot.isStopperOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Nectar Blocker (B)", robot.isNectarBlockerOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Flower Arm (X)", robot.isFlowerArmOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Shooter (Y)", robot.isShooterActive() ? "ACTIVE" : "STOPPED");
        telemetry.addData("Turret Tracking (Dpad Up)", robot.turret.isTracking() ? "ON" : "OFF");
        telemetry.addData("Turret Angle (deg)", "%.1f / +-%.1f", robot.turret.getTurretAngleDeg(), robot.turret.getMaxTurretAngleDeg());
        telemetry.addData("Turret Trim (deg)", "%.1f", robot.turret.getTrimDeg());
        addBulkCacheTelemetry();
        telemetry.update();
    }

    // ---------------- Helpers ----------------

    private boolean isSlowMode() {
        return gamepad1.left_trigger > TRIGGER_THRESHOLD;
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }

    // ================= Lynx bulk-cache flex (safe to delete) =================

    /**
     * Prints Lynx bulk-caching diagnostics. The round-trip vs cached-read timing is sampled at
     * 2 Hz: it clears the cache, times the first read (real hub transaction), then times a second
     * read (served from cache). Robot.update() clears the cache again at the top of the next loop,
     * so this doesn't affect the control loop.
     */
    private void addBulkCacheTelemetry() {
        diagLoopCount++;
        long now = System.nanoTime();

        if (now - lastDiagNs > 500_000_000L) {
            lastDiagNs = now;

            for (LynxModule hub : hubs) hub.clearBulkCache();
            long t0 = System.nanoTime();
            robot.shooter.getShooterVel();
            long t1 = System.nanoTime();
            robot.shooter.getShooterVel();
            long t2 = System.nanoTime();

            double firstMs = (t1 - t0) / 1e6;
            double cachedUs = (t2 - t1) / 1e3;
            firstReadMs = firstReadMs == 0 ? firstMs : 0.7 * firstReadMs + 0.3 * firstMs;
            cachedReadUs = cachedReadUs == 0 ? cachedUs : 0.7 * cachedReadUs + 0.3 * cachedUs;

            // Voltage/current are separate hub commands, so they ride the same slow 2 Hz sample
            if (hubVolts == null) {
                hubVolts = new double[hubs.size()];
                hubAmps = new double[hubs.size()];
            }
            for (int i = 0; i < hubs.size(); i++) {
                hubVolts[i] = hubs.get(i).getInputVoltage(VoltageUnit.VOLTS);
                hubAmps[i] = hubs.get(i).getCurrent(CurrentUnit.AMPS);
            }
        }

        double hz = robot.getLoopHz();
        double loopMs = hz > 0 ? 1000.0 / hz : 0;
        double speedup = cachedReadUs > 0 ? (firstReadMs * 1000.0) / cachedReadUs : 0;
        double ioSharePct = loopMs > 0 ? (firstReadMs / loopMs) * 100.0 : 0;

        telemetry.addLine("=========== LYNX BULK CACHE ===========");
        telemetry.addData("Hubs / Mode", "%d x %s", hubs.size(),
                hubs.isEmpty() ? "n/a" : hubs.get(0).getBulkCachingMode());
        telemetry.addData("Hub round-trip (1st read)", "%.3f ms", firstReadMs);
        telemetry.addData("Cached read (2nd+ read)", "%.2f us", cachedReadUs);
        telemetry.addData("Cache speedup", "%.0fx", speedup);
        telemetry.addData("Loop time", "%.2f ms (%.0f Hz)", loopMs, hz);
        telemetry.addData("Hub I/O share of loop", "%.1f %%", ioSharePct);
        telemetry.addData("Loops (1 cache clear each)", diagLoopCount);

        if (hubVolts != null) {
            for (int i = 0; i < hubs.size(); i++) {
                LynxModule hub = hubs.get(i);
                telemetry.addData(
                        String.format("Hub %d (addr %d%s)", i, hub.getModuleAddress(),
                                hub.isParent() ? ", parent" : ""),
                        "%.2f V  %.2f A", hubVolts[i], hubAmps[i]);
            }
        }
    }
}