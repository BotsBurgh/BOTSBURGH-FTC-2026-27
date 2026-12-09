package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

public class HiveDetector {

    public static String deviceName = "limelight";

    private final Limelight3A ll;
    private final int tagId;
    private boolean seesTag = false;
    private boolean everSeen = false;   // stays true once the tag has been seen

    public HiveDetector(HardwareMap hw, int pipeline, int tagId) {
        this.tagId = tagId;
        ll = hw.get(Limelight3A.class, deviceName);
        ll.setPollRateHz(60);
        ll.pipelineSwitch(pipeline);
        ll.start();
    }

    /** Call every loop. */
    public void update() {
        seesTag = false;

        LLResult result = ll.getLatestResult();
        if (result == null || !result.isValid()) return;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;

        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getFiducialId() == tagId) {
                seesTag = true;
                everSeen = true;
                break;
            }
        }
    }

    public boolean seesTag() { return seesTag; }
    public boolean everSeen() { return everSeen; }
    public int getTagId() { return tagId; }

    public void stop() { ll.stop(); }
}