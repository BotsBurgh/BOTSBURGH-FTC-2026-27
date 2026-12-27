package org.firstinspires.ftc.teamcode.subsystems.vision;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

public class HiveDetector {

    public enum Side { BLUE, RED }

    public static String deviceName = "huskylens";

    // TODO: fill in real AprilTag IDs
    private static final int[] BLUE_CLOSE = {1, 2};
    private static final int[] BLUE_FAR   = {3, 4};
    private static final int[] RED_CLOSE  = {5, 6};
    private static final int[] RED_FAR    = {7, 8};

    private static final long MIN_READ_NS = 40_000_000L;   // each read is an I2C transaction, so cap at ~25 Hz

    private final HuskyLens husky;
    private final int[] closeIds;
    private final int[] farIds;

    private HuskyLens.Block[] cache = new HuskyLens.Block[0];
    private long lastReadNs = 0;

    private boolean everSeenClose = false;
    private boolean everSeenFar = false;

    // Timed look state
    private final ElapsedTime windowTimer = new ElapsedTime();
    private boolean windowOpen = false;
    private boolean found = false;

    public HiveDetector(HardwareMap hw, Side side) {
        boolean blue = side == Side.BLUE;
        closeIds = blue ? BLUE_CLOSE : RED_CLOSE;
        farIds   = blue ? BLUE_FAR   : RED_FAR;

        husky = hw.get(HuskyLens.class, deviceName);
        husky.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
    }

    /** False if the lens isn't answering on I2C (check the cable and the lens's protocol setting). */
    public boolean isConnected() { return husky.knock(); }

    // ---------------- Instant checks ----------------

    /** True if a close-hive tag for our side is visible right now. */
    public boolean checkClose() {
        boolean seen = sees(closeIds);
        if (seen) everSeenClose = true;
        return seen;
    }

    /** True if a far-hive tag for our side is visible right now. */
    public boolean checkFar() {
        boolean seen = sees(farIds);
        if (seen) everSeenFar = true;
        return seen;
    }

    public boolean everSeenClose() { return everSeenClose; }
    public boolean everSeenFar()   { return everSeenFar; }

    // ---------------- Timed looks (Ivy commands) ----------------

    /** Look for a close tag for up to `seconds`. Ends early if seen. */
    public Command lookClose(double seconds) { return look(this::checkClose, seconds); }

    /** Look for a far tag for up to `seconds`. Ends early if seen. */
    public Command lookFar(double seconds) { return look(this::checkFar, seconds); }

    /** Result of the most recent lookClose/lookFar. */
    public boolean found() { return found; }

    private Command look(BooleanSupplier check, double seconds) {
        return sequential(
                instant(() -> { found = false; windowOpen = true; windowTimer.reset(); }),
                waitUntil(() -> {
                    if (check.getAsBoolean()) found = true;
                    if (found || windowTimer.seconds() >= seconds) windowOpen = false;
                    return !windowOpen;
                })
        );
    }

    public void stop() { /* the HuskyLens has nothing to shut down */ }

    // ---------------- Reading ----------------

    private HuskyLens.Block[] blocks() {
        long now = System.nanoTime();
        if (now - lastReadNs > MIN_READ_NS) {
            HuskyLens.Block[] fresh = husky.blocks();
            cache = fresh != null ? fresh : new HuskyLens.Block[0];
            lastReadNs = now;
        }
        return cache;
    }

    private boolean sees(int[] ids) {
        for (HuskyLens.Block b : blocks()) {
            for (int want : ids) {
                if (b.id == want) return true;
            }
        }
        return false;
    }
}