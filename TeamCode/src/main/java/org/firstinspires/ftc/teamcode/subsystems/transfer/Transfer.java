package org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Configurable
public class Transfer {

    // ---- transfer1 velocity PID (live in Panels) ----
    public static boolean usePid1 = true;    // false = raw power, like before
    public static double speed1 = 1500;      // ticks/s at full speed (MEASURE: ~80-85% of max)
    public static double kP = 10, kI = 0, kD = 0, kF = 12;

    private final DcMotor transfer;          // transfer 0: raw power
    private final DcMotorEx transfer1;       // transfer 1: velocity PID

    private double applied1 = Double.NaN;
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;

    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer1 = hardwareMap.get(DcMotorEx.class, "transfer1");

        transfer1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPidf();
    }

    // ---------------- transfer 1 (PID) ----------------

    /** dir: -1..1, scaled by speed1. Only writes to the hub when the value changes. */
    private void run1(double dir) {
        applyPidf();
        double v = usePid1 ? dir * speed1 : dir;
        if (v == applied1) return;
        applied1 = v;

        if (usePid1) {
            if (dir == 0) { transfer1.setVelocity(0); transfer1.setPower(0); }
            else transfer1.setVelocity(v);
        } else {
            transfer1.setPower(dir);
        }
    }

    private void applyPidf() {
        if (kP != appliedP || kI != appliedI || kD != appliedD || kF != appliedF) {
            appliedP = kP; appliedI = kI; appliedD = kD; appliedF = kF;
            transfer1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(kP, kI, kD, kF));
        }
    }

    // ---------------- Same API as before ----------------

    public void setPower(double power) {
        transfer.setPower(power);
        run1(power);
    }

    public void forward() {
        transfer.setPower(1.0);
        run1(-1);
    }

    public void reverse() {
        transfer.setPower(-1.0);
        run1(1);
    }

    public void transfer0forward() { transfer.setPower(1.0); }
    public void transfer0reverse() { transfer.setPower(-1.0); }
    public void transfer1forward() { run1(1); }
    public void transfer1reverse() { run1(-1); }

    public void stop() {
        transfer.setPower(0);
        run1(0);
    }

    // Stop one motor without touching the other
    public void stop0() { transfer.setPower(0); }
    public void stop1() { run1(0); }

    // ---------------- Telemetry ----------------

    public double getVel1() { return transfer1.getVelocity(); }
}