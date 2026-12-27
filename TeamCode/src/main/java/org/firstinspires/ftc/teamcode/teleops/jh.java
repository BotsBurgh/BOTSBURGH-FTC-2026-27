package org.firstinspires.ftc.teamcode.teleops;
import java.util.*;
import java.util.stream.IntStream;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

/**
 * Flywheel auto-tuner. Standalone, shows results on telemetry only.
 *   A = identify kS / kV and calculate kP     Y = polish kP with closed-loop trials
 *   B = abort anything running (motors stop)
 * REMOVE ALL BALLS before running. Use a fresh battery.
 */
@TeleOp(name = "bro,DONTRunThisbro", group = "Test")
public class jh extends LinearOpMode {

    // ---------------- Settings: check these ----------------
    static final String LEFT_NAME = "shooterL";
    static final String RIGHT_NAME = "shooterR";
    static final boolean RIGHT_REVERSED = true;      // flip if the two wheels fight each other

    static final double NOMINAL_V = 13.0;            // gains are normalized to this battery voltage
    static final double SAFE_MAX_VEL = 1400;         // ticks/s. The test never goes above this.
    static final double[] TEST_POWERS = {0.15, 0.25, 0.35, 0.45, 0.55};
    static final double HOLD_S = 3.0;                // time at each power. Raise if "not settled" shows up.
    static final double RAMP_PER_S = 0.03;           // breakaway ramp rate (power per second)
    static final double BREAKAWAY_VEL = 15;          // ticks/s that counts as "started moving"
    static final double SPEEDUP = 4.0;               // how much faster than natural speed-up kP should make it
    static final double FILTER_ALPHA = 0.5;          // velocity smoothing, same as the controller
    static final double SETTLE_LOW_S = 3.5;          // polish trial: time to settle at the low speed
    static final double MEASURE_S = 2.5;             // polish trial: time measured after the jump
    static final double OVERSHOOT_PENALTY = 2.0;     // overshoot counts this many times worse in the cost
    static final int POLISH_ITERATIONS = 5;

    // ---------------- Hardware ----------------
    private DcMotorEx left, right;
    private VoltageSensor battery;
    private double cachedV = 12;
    private final ElapsedTime vTimer = new ElapsedTime();
    private final ElapsedTime statusTimer = new ElapsedTime();

    // ---------------- Results ----------------
    private boolean identified = false, polished = false, aborted = false;
    private double kSRamp = Double.NaN, kSFit = Double.NaN, kV = Double.NaN, tau = Double.NaN;
    private double kPCalc = Double.NaN, kPPolished = Double.NaN;
    private double vMax = 0, avgVolts = Double.NaN, maxResidual = Double.NaN;
    private double spinUpThr = 0, overspeedTol = 0;
    private double costBefore = Double.NaN, costAfter = Double.NaN;
    private String notes = "";

    // Controller state used during polish trials
    private double filtered = 0;
    private boolean spinningUp = false;

    @Override
    public void runOpMode() {
        left = hardwareMap.get(DcMotorEx.class, LEFT_NAME);
        right = hardwareMap.get(DcMotorEx.class, RIGHT_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();
        cachedV = battery.getVoltage();

        left.setDirection(DcMotorSimple.Direction.FORWARD);
        right.setDirection(RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("Remove all balls first.");
        telemetry.addLine("A = identify (kS, kV, kP)   Y = polish kP   B = abort");
        telemetry.update();
        waitForStart();

        boolean lastA = false, lastY = false;
        while (opModeIsActive()) {
            if (gamepad1.a && !lastA && !gamepad1.b) runIdentification();
            if (gamepad1.y && !lastY && !gamepad1.b && identified) runPolish();
            lastA = gamepad1.a;
            lastY = gamepad1.y;

            showResults();
            idle();
        }
        setPower(0);
    }

    // ====================================================
    // Steps 1 and 2: identify kS and kV, then calculate kP
    // ====================================================

    private void runIdentification() {
        aborted = false; identified = false; polished = false; notes = "";
        kSRamp = kSFit = kV = tau = kPCalc = kPPolished = Double.NaN;

        // ---- kS: slowly ramp power until the wheel starts moving ----
        double sum = 0; int n = 0;
        for (int trial = 0; trial < 3 && !shouldStop(); trial++) {
            if (!coastDown()) break;
            ElapsedTime t = new ElapsedTime();
            while (!shouldStop()) {
                double p = t.seconds() * RAMP_PER_S;
                if (p > 0.6) { notes += "No breakaway below 60% power. "; break; }
                setPower(p);
                if (Math.abs(vel()) > BREAKAWAY_VEL) { sum += p * volts() / NOMINAL_V; n++; break; }
                status("Step 1: finding breakaway power (trial " + (trial + 1) + "/3)");
                idle();
            }
        }
        setPower(0);
        if (aborted) return;
        kSRamp = n > 0 ? sum / n : Double.NaN;

        // ---- kV: hold several powers, record steady speed ----
        if (!coastDown()) return;
        List<Double> ps = new ArrayList<>();
        List<Double> vs = new ArrayList<>();
        List<Double> taus = new ArrayList<>();
        double voltSum = 0;

        for (double p : TEST_POWERS) {
            if (shouldStop()) break;
            double vStart = vel();
            List<double[]> samples = new ArrayList<>();
            ElapsedTime t = new ElapsedTime();
            boolean tooFast = false;

            setPower(p);
            while (t.seconds() < HOLD_S && !shouldStop()) {
                double v = vel();
                samples.add(new double[]{t.seconds(), v});
                if (v > SAFE_MAX_VEL) { tooFast = true; break; }
                status(String.format("Step 2: holding power %.2f", p));
                idle();
            }
            double vNow = volts();
            if (aborted) break;
            if (tooFast) { notes += "Stopped at power " + p + " (hit SAFE_MAX_VEL). "; break; }

            double vss = meanBetween(samples, HOLD_S - 0.5, HOLD_S + 1);
            double vPrev = meanBetween(samples, HOLD_S - 1.0, HOLD_S - 0.5);
            if (Math.abs(vss - vPrev) > 0.03 * Math.max(vss, 1)) {
                notes += String.format("Not settled at %.2f (raise HOLD_S). ", p);
            }

            ps.add(p * vNow / NOMINAL_V);     // power equivalent at the nominal voltage
            vs.add(vss);
            voltSum += vNow;

            // spin-up time constant: time to cover 63.2% of the change
            if (vss - vStart > 100) {
                double goal = vStart + 0.632 * (vss - vStart);
                for (double[] s : samples) {
                    if (s[1] >= goal) { taus.add(s[0]); break; }
                }
            }
        }
        setPower(0);
        if (aborted) return;

        if (ps.size() < 3) {
            notes += "Fewer than 3 usable points. Lower TEST_POWERS or raise SAFE_MAX_VEL. ";
            return;
        }

        // ---- Fit  power = kS + kV * velocity  (least squares) ----
        int m = ps.size();
        double sx = 0, sy = 0, sxx = 0, sxy = 0, vTop = 0;
        for (int i = 0; i < m; i++) {
            double x = vs.get(i), y = ps.get(i);
            sx += x; sy += y; sxx += x * x; sxy += x * y;
            vTop = Math.max(vTop, x);
        }
        double denom = m * sxx - sx * sx;
        kV = (m * sxy - sx * sy) / denom;
        kSFit = (sy - kV * sx) / m;

        maxResidual = 0;
        for (int i = 0; i < m; i++) {
            maxResidual = Math.max(maxResidual, Math.abs(ps.get(i) - (kSFit + kV * vs.get(i))));
        }

        // ---- Calculate gains ----
        if (!taus.isEmpty()) {
            double s = 0;
            for (double x : taus) s += x;
            tau = s / taus.size();
        }
        kPCalc = (SPEEDUP - 1.0) * kV;       // closed-loop speed-up factor = 1 + kP / kV
        vMax = vTop;
        avgVolts = voltSum / m;
        spinUpThr = 0.06 * vMax;
        overspeedTol = 0.03 * vMax;
        kPPolished = kPCalc;
        identified = true;
    }

    // ====================================================
    // Step 3: polish kP with closed-loop trials
    // ====================================================

    private void runPolish() {
        aborted = false; polished = false;
        double low = 0.5 * vMax;
        double high = Math.min(0.85 * vMax, 0.9 * SAFE_MAX_VEL);

        double best = kPCalc;
        double bestCost = runTrial(best, low, high, "baseline");
        costBefore = bestCost;
        double step = 0.5;

        for (int i = 0; i < POLISH_ITERATIONS && !shouldStop(); i++) {
            double up = best * (1 + step), down = Math.max(0, best * (1 - step));
            double cUp = runTrial(up, low, high, "kP up " + (i + 1));
            if (aborted) break;
            double cDown = runTrial(down, low, high, "kP down " + (i + 1));
            if (aborted) break;

            if (cUp < bestCost && cUp <= cDown) { best = up; bestCost = cUp; }
            else if (cDown < bestCost)          { best = down; bestCost = cDown; }
            else                                { step *= 0.5; }
        }
        setPower(0);
        if (aborted) return;
        kPPolished = best;
        costAfter = bestCost;
        polished = true;
    }

    /** Settle at a low speed, jump to a high speed, and return the tracking cost over the jump. */
    private double runTrial(double kP, double low, double high, String label) {
        filtered = vel();
        spinningUp = false;
        runClosedLoop(low, SETTLE_LOW_S, kP, false, label + ": settling");
        return runClosedLoop(high, MEASURE_S, kP, true, label + ": measuring");
    }

    private double runClosedLoop(double target, double seconds, double kP, boolean measure, String label) {
        ElapsedTime t = new ElapsedTime();
        double last = 0, cost = 0;
        while (t.seconds() < seconds && !shouldStop()) {
            double now = t.seconds();
            double dt = now - last;
            last = now;

            double v = vel();
            setPower(control(v, target, volts(), kP));

            if (measure) {
                double e = target - v;
                cost += Math.abs(e) * dt * (e < 0 ? OVERSHOOT_PENALTY : 1.0);
            }
            status("Step 3: " + label);
            idle();
        }
        return cost;
    }

    /** Same controller as the robot code: spin up at full power, hold with kS + kV + kP, coast if too fast. */
    private double control(double v, double target, double volts, double kP) {
        if (v > SAFE_MAX_VEL) return 0;                       // safety
        filtered = FILTER_ALPHA * v + (1 - FILTER_ALPHA) * filtered;
        if (target <= 0) { spinningUp = false; return 0; }

        double error = target - filtered;
        if (error > spinUpThr) spinningUp = true;
        else if (error < spinUpThr * 0.5) spinningUp = false;

        if (spinningUp) return 1.0;
        if (filtered > target + overspeedTol) return 0;

        double power = (kSFit + kV * target + kP * error) * NOMINAL_V / Math.max(volts, 9.0);
        return Math.max(0, Math.min(1, power));
    }

    // ====================================================
    // Helpers
    // ====================================================

    private double vel() { return left.getVelocity(); }

    private void setPower(double p) {
        left.setPower(p);
        right.setPower(p);
    }

    private double volts() {
        if (vTimer.milliseconds() > 250) {
            cachedV = battery.getVoltage();
            vTimer.reset();
        }
        return cachedV;
    }

    /** True if we should stop what we're doing (B pressed, or the OpMode ended). Cuts the motors. */
    /** True if we should stop what we're doing (B pressed, or the OpMode ended). Cuts the motors. */
    private boolean shouldStop() {
        if (!opModeIsActive() || gamepad1.b) {
            aborted = true;
            setPower(0);
            return true;
        }
        return false;
    }

    /** Power off and wait for the flywheel to coast to a stop. */
    private boolean coastDown() {
        setPower(0);
        ElapsedTime t = new ElapsedTime();
        while (Math.abs(vel()) > 20 && t.seconds() < 20 && !shouldStop()) {
            status("Waiting for the flywheel to stop...");
            idle();
        }
        return !aborted;
    }

    private static double meanBetween(List<double[]> samples, double t0, double t1) {
        double sum = 0; int n = 0;
        for (double[] s : samples) {
            if (s[0] >= t0 && s[0] < t1) { sum += s[1]; n++; }
        }
        return n > 0 ? sum / n : 0;
    }

    private void status(String line) {
        if (statusTimer.milliseconds() < 100) return;
        statusTimer.reset();
        telemetry.addLine(line);
        telemetry.addData("velocity (ticks/s)", "%.0f", vel());
        telemetry.addData("battery (V)", "%.2f", volts());
        telemetry.addLine("B = abort");
        telemetry.update();
    }


    /** Relay auto-tuner: samples (t, y) from a relay test -> {Kp, Ki, Kd, Ku, Pu}, or null if too little data. */
    static double[] relayTune(double[] t, double[] y, double d, double sp) {
        List<Double> up = new ArrayList<>();                    // upward zero-crossings of (y - sp), linearly interpolated
        for (int i = 1; i < y.length; i++)
            if (y[i - 1] < sp && y[i] >= sp) up.add(t[i - 1] + (sp - y[i - 1]) / (y[i] - y[i - 1]) * (t[i] - t[i - 1]));
        if (up.size() < 3) return null;
        double Pu = robustMedian(IntStream.range(1, up.size()).mapToDouble(i -> up.get(i) - up.get(i - 1)).toArray());
        double[] amp = new double[up.size() - 1];
        for (int c = 0; c < amp.length; c++) {                  // half peak-to-peak amplitude of each oscillation cycle
            double hi = -1e18, lo = 1e18;
            for (int i = 0; i < y.length; i++) if (t[i] >= up.get(c) && t[i] < up.get(c + 1)) { hi = Math.max(hi, y[i]); lo = Math.min(lo, y[i]); }
            amp[c] = (hi - lo) / 2;
        }
        double Ku = 4 * d / (Math.PI * robustMedian(amp));      // describing-function approximation of the relay's ultimate gain
        double Kp = 0.6 * Ku, Ki = Kp / (Pu / 2), Kd = Kp * Pu / 8;   // Ziegler-Nichols classic PID
        return new double[]{Kp, Ki, Kd, Ku, Pu};
    }
    static double robustMedian(double[] v) {                    // median after rejecting outliers beyond 3 scaled MADs
        double m = med(v), mad = med(Arrays.stream(v).map(x -> Math.abs(x - m)).toArray());
        return med(Arrays.stream(v).filter(x -> mad == 0 || Math.abs(x - m) <= 3 * 1.4826 * mad).toArray());
    }
    static double med(double[] v) { double[] s = v.clone(); Arrays.sort(s); int n = s.length; return n % 2 == 1 ? s[n / 2] : (s[n / 2 - 1] + s[n / 2]) / 2; }

    private void showResults() {
        if (statusTimer.milliseconds() < 100) return;
        statusTimer.reset();

        telemetry.addLine(aborted ? "ABORTED" : "Idle.  A = identify   Y = polish kP   B = abort");
        telemetry.addData("Battery (V)", "%.2f", volts());
        if (!notes.isEmpty()) telemetry.addData("Notes", notes);

        if (identified) {
            telemetry.addLine("---- copy into ShooterConfig ----");
            telemetry.addData("kS (from fit)", "%.4f", kSFit);
            telemetry.addData("kS (from ramp, for comparison)", "%.4f", kSRamp);
            telemetry.addData("kV", "%.6f", kV);
            telemetry.addData("kP (calculated)", "%.6f", kPCalc);
            telemetry.addData("kP (polished)", polished ? String.format("%.6f", kPPolished) : "press Y");
            telemetry.addData("spinUpThreshold", "%.0f", spinUpThr);
            telemetry.addData("overspeedTolerance", "%.0f", overspeedTol);
            telemetry.addData("nominalVoltage (test avg)", "%.2f", avgVolts);
            telemetry.addLine("---- quality ----");
            telemetry.addData("Spin-up time constant (s)", "%.2f", tau);
            telemetry.addData("Max fit error (power)", "%.4f", maxResidual);
            telemetry.addData("Top speed tested", "%.0f", vMax);
            if (polished) {
                telemetry.addData("Cost before / after", "%.0f / %.0f", costBefore, costAfter);
            }
        }
        telemetry.update();
    }
}

