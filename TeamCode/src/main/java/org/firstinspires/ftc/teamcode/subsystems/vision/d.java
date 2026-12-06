//package org.firstinspires.ftc.teamcode.vision;
//
//import android.util.Size;
//
//import com.bylazar.configurables.annotations.Configurable;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//import org.opencv.core.Point;
//import java.util.List;
//import java.util.concurrent.TimeUnit;
//
///** Decides if the hive is tipped from the rotation of an AprilTag on it. Call update() in init_loop. */
//@Configurable
//public class HiveDetector {
//
//    // ---- Tunables ----
//    public static String cameraName = "Webcam 1";   // must match the name in your robot config
//    public static int tagId = -1;                    // -1 = any tag; set to the hive tag's ID
//    public static double uprightDeg = 0;             // tag top-edge angle when upright (measure)
//    public static double tippedDeg = 90;             // tag top-edge angle when tipped (measure)
//    public static int minVotes = 15;
//    public static boolean lockExposure = true;
//    public static long exposureMs = 10;
//    public static int gain = 100;
//    public static boolean lockFocus = true;
//    public static double focusLength = 0;            // 0 = far; raise if the tag is soft (range varies by camera)
//
//    private final VisionPortal portal;
//    private final AprilTagProcessor tags;
//    private boolean configured = false;
//
//    private int uprightVotes = 0, tippedVotes = 0;
//    private double lastAngle = Double.NaN;
//
//    public HiveDetector(HardwareMap hw) {
//        tags = new AprilTagProcessor.Builder().build();
//        portal = new VisionPortal.Builder()
//                .setCamera(hw.get(WebcamName.class, cameraName))
//                .setCameraResolution(new Size(640, 480))
//                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
//                .addProcessor(tags)
//                .build();
//    }
//
//    /** Call every init_loop. */
//    public void update() {
//        if (!configured && portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
//            configureCamera();
//            configured = true;
//        }
//
//        List<AprilTagDetection> dets = tags.getDetections();
//        for (AprilTagDetection d : dets) {
//            if (tagId >= 0 && d.id != tagId) continue;
//            Point[] c = d.corners;
//            if (c == null || c.length < 2) continue;
//
//            double dx = c[1].x - c[0].x;
//            double dy = c[1].y - c[0].y;
//            lastAngle = Math.toDegrees(Math.atan2(dy, dx));
//
//            if (angleDiff(lastAngle, tippedDeg) < angleDiff(lastAngle, uprightDeg)) tippedVotes++;
//            else uprightVotes++;
//            break;
//        }
//    }
//
//    private void configureCamera() {
//        try {
//            if (lockExposure) {
//                ExposureControl exp = portal.getCameraControl(ExposureControl.class);
//                if (exp.isModeSupported(ExposureControl.Mode.Manual)) {
//                    exp.setMode(ExposureControl.Mode.Manual);
//                    long min = exp.getMinExposure(TimeUnit.MILLISECONDS);
//                    long max = exp.getMaxExposure(TimeUnit.MILLISECONDS);
//                    exp.setExposure(Math.max(min, Math.min(max, exposureMs)), TimeUnit.MILLISECONDS);
//                }
//                GainControl g = portal.getCameraControl(GainControl.class);
//                g.setGain(Math.max(g.getMinGain(), Math.min(g.getMaxGain(), gain)));
//            }
//            if (lockFocus) {
//                FocusControl f = portal.getCameraControl(FocusControl.class);
//                if (f.isModeSupported(FocusControl.Mode.Fixed)) {
//                    f.setMode(FocusControl.Mode.Fixed);
//                    double min = f.getMinFocusLength();
//                    double max = f.getMaxFocusLength();
//                    f.setFocusLength(Math.max(min, Math.min(max, focusLength)));
//                }
//            }
//        } catch (Exception ignored) {
//            // some cameras don't expose every control; detection still works with auto settings
//        }
//    }
//
//    private static double angleDiff(double a, double b) {
//        double d = Math.abs(a - b) % 360;
//        return d > 180 ? 360 - d : d;
//    }
//
//    public boolean isConfident() { return uprightVotes + tippedVotes >= minVotes; }
//    public boolean isTipped() { return tippedVotes > uprightVotes; }
//    public double getLastAngle() { return lastAngle; }
//    public int getUprightVotes() { return uprightVotes; }
//    public int getTippedVotes() { return tippedVotes; }
//
//    /** Call at START after latching the result. Frees USB bandwidth and CPU. */
//    public void close() { portal.close(); }
//}