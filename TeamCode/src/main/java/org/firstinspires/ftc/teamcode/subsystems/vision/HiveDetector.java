
package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class HiveDetector {

    public static String deviceName = "limelight";
    public static int pipeline = 1;
    public static int tagId = 30;

    private final Limelight3A ll;

    private boolean seesTag = false;

    public HiveDetector(HardwareMap hw) {
        ll = hw.get(Limelight3A.class, deviceName);

        ll.setPollRateHz(60);
        ll.pipelineSwitch(pipeline);
        ll.start();
    }

    public void update() {

        seesTag = false;

        LLResult result = ll.getLatestResult();

        if (result == null || !result.isValid()) return;

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null) return;

        for (LLResultTypes.FiducialResult tag : tags) {

            if (tag.getFiducialId() == tagId) {
                seesTag = true;
                break;
            }
        }
    }

    public boolean seesTag() {
        return seesTag;
    }

    public void stop() {
        ll.stop();
    }
}
