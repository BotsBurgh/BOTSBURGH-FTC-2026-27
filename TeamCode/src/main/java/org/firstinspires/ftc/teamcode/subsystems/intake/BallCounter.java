//package org.firstinspires.ftc.teamcode.subsystems.intake;
//
//import com.qualcomm.robotcore.hardware.DistanceSensor;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//
///** Counts balls (pollen and nectar) passing a distance sensor at the intake. */
//public class BallCounter {
//
//    public static final int MAX_BALLS = 4;              // game limit
//
//    // Tune these on the robot
//    private static final double BALL_DISTANCE_CM = 6.0; // closer than this = ball there
//    private static final double SEEN_MS = 20;           // ignores noise
//    private static final double GONE_MS = 60;           // ignores the holes in the balls
//
//    private final DistanceSensor sensor;
//
//    private int count = 0;
//    private boolean ballThere = false;
//    private long changeSinceNs = 0;    // when the reading started disagreeing with ballThere
//    private int arrivalDir = 0;        // intake direction when the ball showed up
//    private double lastCm = 0;
//
//    public BallCounter(HardwareMap hardwareMap) {
//        sensor = hardwareMap.get(DistanceSensor.class, "intakeDistance");
//    }
//
//    /** Call every loop. intakeDir: 1 = in, -1 = out, 0 = stopped. */
//    public void update(int intakeDir) {
//        lastCm = sensor.getDistance(DistanceUnit.CM);
//        boolean reading = lastCm < BALL_DISTANCE_CM;
//        long now = System.nanoTime();
//
//        if (reading == ballThere) {
//            changeSinceNs = 0;
//            return;
//        }
//        if (changeSinceNs == 0) changeSinceNs = now;
//
//        double neededMs = reading ? SEEN_MS : GONE_MS;
//        if (now - changeSinceNs < neededMs * 1e6) return;
//
//        ballThere = reading;
//        changeSinceNs = 0;
//
//        if (ballThere) {
//            arrivalDir = intakeDir;
//        } else if (intakeDir == arrivalDir) {
//            // Ball went all the way past. (If the intake flipped, it backed out, so skip it.)
//            setCount(count + intakeDir);
//        }
//    }
//
//    public void setCount(int n) { count = Math.max(0, Math.min(MAX_BALLS, n)); }
//    public int getCount() { return count; }
//    public boolean isFull() { return count >= MAX_BALLS; }
//    public double getDistanceCm() { return lastCm; }
//}