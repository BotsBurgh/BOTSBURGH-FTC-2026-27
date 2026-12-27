package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.config.PoseStorage;
import org.firstinspires.ftc.teamcode.config.TeleopConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

@TeleOp(name = "TeleMAIN", group = "comp")
public class TeleopMain extends OpMode {

    public static final Pose RESET_POSE_A = new Pose(12, 130, Math.toRadians(180));
    public static final Pose RESET_POSE_B = new Pose(9, 5, Math.toRadians(180));

    private static final double SLOW_MODE_TRIGGER = 0.5;
    private static final double MECHANISM_TRIGGER = 0.1;
    private static final double DEADBAND = 0.02;
    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private static final double SHOOT_TIMEOUT_S = 1.5;
    private static final long TELEMETRY_PERIOD_NS = 250_000_000L;   // 10 Hz

    private Robot robot;
    private RobotCommands commands;

    private Pose startPose;
    private boolean carriedPose = false;

    private boolean lastA, lastB, lastX, lastY, lastR3, lastDpadDown;
    private boolean lastShare, lastOptions;
    private boolean lastTrimLeft, lastTrimRight;

    private boolean lastShooting;
    private long lastNectarNs = 0;
    private long lastTelemetryNs = 0;



    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private static final boolean GRAPH_SHOOTER = true;   // turn off for matches

    private boolean alwaysTrack = true;

    public void toggleAlwaysTrack() { alwaysTrack = !alwaysTrack; }
    public boolean isAlwaysTracking() { return alwaysTrack; }


    @Override
    public void init() {
        Scheduler.reset();

        Pose saved = PoseStorage.consume();
        carriedPose = saved != null;
        startPose = carriedPose ? saved : RESET_POSE_B;
        TurretConfig.turretZeroOffsetDeg = PoseStorage.hasTurret() ? PoseStorage.consumeTurret() : 0;

        robot = new Robot(hardwareMap, startPose);
        commands = robot.commands;
        RobotCommands.SHOOT_TIMEOUT_S = SHOOT_TIMEOUT_S;   //doesitafterrobot

        telemetry.setMsTransmissionInterval(250);
    }

    @Override
    public void init_loop() {
        robot.reapplyStartPose(); //this is what saved pose transfer

        telemetry.addData("Start pose from", carriedPose ? "AUTO" : "RESET_POSE_B");
        addPose("Pose", robot.getPose());
        telemetry.update();
    }

    @Override
    public void start() {
        robot.reapplyStartPose();   // quickcheck
        robot.useFieldHeading();
        robot.update();
    }

    @Override
    public void loop() {
        handleDrive();
        handleIntakeAndTransfer();
        handleServos();
        handleShooting();
        handleAimTrim();
        handlePoseReset();

        robot.update();
        if (GRAPH_SHOOTER) {
            panels.debug("shooter/target", robot.shooter.getTargetVel());
            panels.debug("shooter/actual", robot.shooter.getShooterVel());
            panels.debug("shooter/power", robot.shooter.getPower() * 1000);   // scaled to share the axis
            panels.update(telemetry);
        }
        Scheduler.execute();

        updateRumble();
        updateTelemetry();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        robot.stop();
    }

    //all the input

    private void handleDrive() {
        double scale = gamepad1.left_trigger > SLOW_MODE_TRIGGER ? TeleopConfig.slowModeScale : 1.0;

        double forward = deadband(-gamepad1.left_stick_y) * scale;
        double lateral = deadband(-gamepad1.left_stick_x) * scale;

        boolean lockTurn = commands.isShooting() && !TurretConfig.turretMotorEnabled;
        double turn = deadband(-gamepad1.right_stick_x) * scale;
        // driver 2 can hold b against defense
        robot.driveFieldCentric(forward, lateral, turn, gamepad2.b);
    }

    private void handleIntakeAndTransfer() {
        // intake
        int intakeDir = 0;
        if (gamepad1.right_bumper) intakeDir = 1;
        else if (gamepad1.right_trigger > MECHANISM_TRIGGER) intakeDir = -1;
        robot.setIntake(intakeDir);

        // this is for when shooting
        if (commands.isShooting()) return;

        // Transfer
        int feedDir = 0;
        if (gamepad1.left_bumper) feedDir = 1;
        else if (gamepad1.dpad_up) feedDir = -1;

        if (feedDir != 0) {
            robot.setTransfer(feedDir);                       //both
        } else {
            robot.setTransfer0(intakeDir > 0 ? 1 : 0);        // transfer runs with intake
        }
    }

    private void handleServos() {
        if (gamepad1.a && !lastA) robot.toggleStopper();
        if (gamepad1.x && !lastX) {
            robot.toggleFlowerArm();
        }
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;

    }

    private void handleShooting() {
        // without command override
        if (gamepad1.y && !lastY) robot.toggleShooter();

        // start shooting
        if (gamepad1.right_stick_button && !lastR3) {
            schedule(commands.isShooting() ? commands.stopShoot() : commands.shoot());
        }

        // face goal
        if (gamepad1.dpad_down && !lastDpadDown) {
            schedule(robot.isAiming() ? commands.cancelFaceGoal() : commands.faceGoal());
        }

        lastY = gamepad1.y;
        lastR3 = gamepad1.right_stick_button;
        lastDpadDown = gamepad1.dpad_down;
    }

    private void handleAimTrim() {
        boolean left = gamepad2.dpad_left;
        boolean right = gamepad2.dpad_right;

        if (left && right) {
            if (!(lastTrimLeft && lastTrimRight)) {     //ifboth pressed at same time it resets
                robot.resetAimTrim();
                gamepad2.rumble(200);
            }
        } else if (left && !lastTrimLeft) {
            robot.adjustAimTrimDeg(AIM_TRIM_STEP_DEG);    // CCW
            gamepad2.rumble(60);
        } else if (right && !lastTrimRight) {
            robot.adjustAimTrimDeg(-AIM_TRIM_STEP_DEG);   // CW
            gamepad2.rumble(60);
        }

        lastTrimLeft = left;
        lastTrimRight = right;
    }

    private void handlePoseReset() {
        boolean share = gamepad1.share || gamepad2.share;
        boolean options = gamepad1.options || gamepad2.options;

        if (share && !lastShare) robot.resetPose(RESET_POSE_A);
        if (options && !lastOptions) robot.resetPose(RESET_POSE_B);

        lastShare = share;
        lastOptions = options;
    }

    // Driver feedback

    private void updateRumble() {
        boolean shooting = commands.isShooting();

        if (shooting) {
            // short rumble
            if (!gamepad1.isRumbling()) gamepad1.rumble(70);
            if (!gamepad2.isRumbling()) gamepad2.rumble(70);
        } else if (lastShooting) {
            gamepad1.stopRumble();
            gamepad2.stopRumble();
        }
        lastShooting = shooting;
    }

    private void updateTelemetry() {
        long now = System.nanoTime();
        if (now - lastTelemetryNs <= TELEMETRY_PERIOD_NS) return;
        lastTelemetryNs = now;

        Pose p = robot.getPose();
        telemetry.addData("Zone", TurretConfig.zoneName(p));
        telemetry.addData("Distance / eff (in)", "%.1f / %.1f",
                robot.solution().distance, robot.solution().effDistance);
        telemetry.addData("Hood", "%.2f", robot.hood.get());
        telemetry.addData("Turret angle / desired", "%.1f / %.1f",
                robot.turret.getAngleDeg(), robot.turret.getDesiredDeg());
        telemetry.addData("Turret at limit", robot.turret.atLimit());
        telemetry.addData("Aimed", robot.isAimed());
        telemetry.addData("Aim trim (deg)", "%.1f", robot.getAimTrimDeg());
        telemetry.addData("Shooter target / actual", "%.0f / %.0f",
                robot.shooter.getTargetVel(), robot.shooter.getShooterVel());
        addPose("Pose", p);

        telemetry.addData("ticsk",robot.intake.position());
        telemetry.update();
    }

    private void addPose(String label, Pose p) {
        telemetry.addData(label, "%.1f, %.1f, %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0 : v;
    }
}