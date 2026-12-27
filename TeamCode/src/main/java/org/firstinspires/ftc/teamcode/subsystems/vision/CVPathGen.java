package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;

public class CVPathGen {
    private static final double FIELD = 144;
    private static final double MIDLINE = FIELD / 2;
    private static final double ROBOT_LENGTH = 14;   // CHANGE: front to back
    private static final double ROBOT_WIDTH = 16;    // CHANGE: side to side
    private static final double INTAKE_HALF = 4.5;     // CHANGE: half the intake width
    private static final double MIDLINE_BUFFER = 2;  // room to stop before the line

    private Limelight3A ll;
    private Follower follower;
    private boolean isRed;
    CVCostAlgo algo = new CVCostAlgo();

    Telemetry telemetry;

    public ArrayList<Pose> simBall = new ArrayList<>();
    public boolean simulation = false;
    public Pose simBotPose = new Pose(0, 0, 0);

    private static Matrix cameraAdjustments(Pose robotPose) {
        double heading = robotPose.heading();

        Matrix m = Matrix.rotationTransform(heading - Math.PI / 2).times(CVConstants.createRotationX(-CVConstants.CAMERA_PITCH));
        m = m.times(CVConstants.xyzConverter);
        return m;
    }

    public CVPathGen(HardwareMap hardwareMap, Follower follower, boolean isRed, Telemetry telemetry) {
        this.follower = follower;
        this.isRed = isRed;
        this.telemetry = telemetry;

        ll = hardwareMap.get(Limelight3A.class, "limelight"); //change to your name
        ll.start();
        ll.pipelineSwitch(5); // change to your pipeline

        Weaver.setConfig(new PathConfig()
                .intakeWidth(INTAKE_HALF)
                .robotWidth(ROBOT_LENGTH)   // Marrow: width = forward axis
                .robotHeight(ROBOT_WIDTH)
                .clearance(MIDLINE_BUFFER));
    }

    public CVPathGen(boolean isRed) {
        this.isRed = isRed;
        this.simulation = true;
    }

    /** True if any part of the robot is within the buffer of the midline, or past it. */
    public boolean overMidline(Pose p) {
        double reach = Math.abs(Math.cos(p.heading())) * ROBOT_LENGTH / 2
                + Math.abs(Math.sin(p.heading())) * ROBOT_WIDTH / 2;
        return isRed ? p.x() + reach > MIDLINE - MIDLINE_BUFFER
                : p.x() - reach < MIDLINE + MIDLINE_BUFFER;
    }

    public ArrayList<Pose> getBalls(boolean sim) {
        if (sim) return new ArrayList<>(simBall);
        ArrayList<Pose> absoluteBalls = new ArrayList<>();
        LLResult result = ll.getLatestResult();

        if (result != null && result.isValid()) {
            Pose po = follower.pose();
            for (LLResultTypes.DetectorResult dr : result.getDetectorResults()) {
                if (!"yellow_pollen".equalsIgnoreCase(dr.getClassName())) continue;
                Pose ball = ballConverter(new double[]{
                        Math.toRadians(dr.getTargetXDegrees()),
                        Math.toRadians(dr.getTargetYDegrees())}, po);
                if (ball != null) absoluteBalls.add(ball);
            }
        }
        return absoluteBalls;
    }

    public Pose ballConverter(double[] ball, Pose curpose) {
        Matrix cameraRay = new Matrix(
                new double[][]{
                        {Math.tan(ball[0])},
                        {Math.tan(ball[1])},
                        {1.0}
                }
        );
        Matrix absoluteRay = cameraAdjustments(curpose).times(cameraRay);
        if (absoluteRay.get(2, 0) >= 0) return null; // at or above the horizon

        double dist = -CVConstants.CAMERA_HEIGHT / absoluteRay.get(2, 0);

        double camX = curpose.x() + CVConstants.FORWARD_OFFSET * Math.cos(curpose.heading());
        double camY = curpose.y() + CVConstants.FORWARD_OFFSET * Math.sin(curpose.heading());
        return new Pose(camX + absoluteRay.get(0, 0) * dist,
                camY + absoluteRay.get(1, 0) * dist, 0);
    }

    /** Balls on our side that the robot can reach without crossing the midline. */
    private ArrayList<Pose> ourBalls(Pose po) {
        ArrayList<Pose> balls = getBalls(simulation);
        double limit = ROBOT_WIDTH / 2 + MIDLINE_BUFFER;
        balls.removeIf(b -> isRed ? b.x() > MIDLINE - limit : b.x() < MIDLINE + limit);
        return algo.wallPadding(balls, po);
    }

    public Path pathGen() {
        Pose po = simulation ? simBotPose : follower.pose();
        if (overMidline(po)) return null;

        ArrayList<Pose> balls = ourBalls(po);
        if (balls.isEmpty()) return null;

        // The other half of the field is one big obstacle
        double otherCenterX = isRed ? MIDLINE * 1.5 : MIDLINE * 0.5;
        PathResult result = Weaver.builder()
                .start(PedroPathingConverter.toPoint(po))
                .targets(balls, b -> new Point(b.x(), b.y()))
                .addObstacle(new PolygonZone(new Point(otherCenterX, MIDLINE), MIDLINE, FIELD))
                .maxTargets(4)
                .build();

        if (result.getVisitedTargets().isEmpty()) return null;
        return PedroPathingConverter.toPath(result);
    }

    public ArrayList<Pose> pathGenSim() {
        ArrayList<Pose> ballPoses = new ArrayList<>();
        ArrayList<Pose> balls = ourBalls(simBotPose);
        if (balls.isEmpty()) return null;
        ballPoses.add(simBotPose);
        ballPoses.addAll(algo.combiner(algo.costFunc(balls, simBotPose), simBotPose));
        return ballPoses;
    }
}