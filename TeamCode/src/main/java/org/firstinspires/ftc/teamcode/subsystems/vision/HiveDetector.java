package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

/** Decides if the hive is tipped from an AprilTag on it. Call update() every init_loop. */
@Configurable
public class HiveDetector {

    public static String deviceName = "limelight";
    public static int pipeline = 0;          // AprilTag pipeline
    public static int tagId = -1;            // -1 = any tag; set to the hive tag's ID
    public static int feature = 0;           // 0 = tag roll (deg), 1 = vertical angle ty (deg)
    public static double uprightValue = 0;   // feature reading with the hive upright (MEASURE)
    public static double tippedValue = 30;   // feature reading with the hive tipped (MEASURE)
    public static int minVotes = 15;         // frames needed before trusting the answer
    public static double maxAgeMs = 150;

    private final Limelight3A ll;
    private int uprightVotes = 0, tippedVotes = 0;
    private double lastValue = Double.NaN;
    private boolean latched = false, latchedTipped = false;

    public HiveDetector(HardwareMap hw) {
        ll = hw.get(Limelight3A.class, deviceName);
        ll.setPollRateHz(50);
        ll.pipelineSwitch(pipeline);
        ll.start();
    }

    /** Call every init_loop. */
    public void update() {
        if (latched) return;
        LLResult r = ll.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > maxAgeMs) return;

        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (tags == null || tags.isEmpty()) return;

        for (LLResultTypes.FiducialResult t : tags) {
            if (tagId >= 0 && t.getFiducialId() != tagId) continue;

            lastValue = (feature == 0)
                    ? t.getTargetPoseCameraSpace().getOrientation().getRoll(AngleUnit.DEGREES)
                    : t.getTargetYDegrees();

            if (Math.abs(lastValue - tippedValue) < Math.abs(lastValue - uprightValue)) tippedVotes++;
            else uprightVotes++;
            break;
        }
    }

    public boolean isConfident() { return uprightVotes + tippedVotes >= minVotes; }
    public boolean isTipped() { return latched ? latchedTipped : tippedVotes > uprightVotes; }

    /** Freeze the answer (call at START) so it can't change mid-auto. */
    public void latch() { latchedTipped = tippedVotes > uprightVotes; latched = true; }

    public double getValue() { return lastValue; }
    public int getUprightVotes() { return uprightVotes; }
    public int getTippedVotes() { return tippedVotes; }

    public void stop() { ll.stop(); }
}