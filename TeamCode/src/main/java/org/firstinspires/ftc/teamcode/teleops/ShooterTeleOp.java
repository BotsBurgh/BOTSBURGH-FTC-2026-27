//package org.firstinspires.ftc.teamcode.teleops;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import org.firstinspires.ftc.teamcode.subsystems.turret.Shooter;
//
//@TeleOp(name = "Shooter Testing", group = "Testing")
//public class ShooterTeleOp extends OpMode {
//
//    private Shooter shooter;
//
//    @Override
//    public void init() {
//        shooter = new Shooter(hardwareMap);
//    }
//
//    @Override
//    public void loop() {
//        shooter.update();
//
//        telemetry.addData("Flywheel 1", shooter.getVelocity1());
//        telemetry.addData("Flywheel 2", shooter.getVelocity2());
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        shooter.stop();
//    }
//}