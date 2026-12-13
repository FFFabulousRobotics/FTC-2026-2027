package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Imu;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Manual OpMode", group = "Manual")
public class ManualOpMode extends OpMode {

    Board board = new Board();
    Drive drive = new Drive();
    Imu imu = new Imu();
    ManualIntake intake = new ManualIntake();
    Pinpoint pinpoint = new Pinpoint();
    Shoot shoot = new Shoot();
    private Turret turret;
    private Pose autoPose;
    private boolean startPoseApplied;

    @Override
    public void init() {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        imu.init(hardwareMap);
        autoPose = pinpoint.initForManual(hardwareMap);
        startPoseApplied = false;
        shoot.init(hardwareMap);
        initShooter();
    }

    // Pinpoint 就绪后只写一次，后续移动和 RB 校准都保留。
    private void updatePosition() {
        pinpoint.update();
        if (!startPoseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPose(autoPose != null ? autoPose : Position.START_POSE_1);
            startPoseApplied = true;
            pinpoint.update();
        }
    }

    @Override
    public void init_loop() {
        updatePosition();
        showInitialization();
    }

    private void showInitialization() {
        telemetry.addData("初始位置", autoPose != null ? "继承自动终点" : "START1");
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        if (!startPoseApplied) telemetry.addLine("等待定位就绪，请保持静止");
        showPose();
        telemetry.update();
    }

    protected void initShooter() {
        board.init(hardwareMap);
        shoot.setShootMode(true);
        turret = new Turret();
        turret.init(hardwareMap);
    }

    protected double updateShooter(double shotSeconds) {
        double velocity = shoot.update();
        turret.update();
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        if(gamepad1.dpad_left && gamepad1.dpad_right) turret.resetFeed();
        else if(left) turret.feedforward(true);
        else if(right) turret.feedforward(false);

        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        if(gamepad1.dpad_up && gamepad1.dpad_down) board.resetFeed();
        else if(up) board.feedforward(true);
        else if(down) board.feedforward(false);
        board.update(shotSeconds);
        return velocity;
    }

    @Override
    public void loop() {
        updatePosition();
        if (!startPoseApplied) {
            showInitialization();
            return;
        }
        if (gamepad1.rightBumperWasPressed()) {
            pinpoint.setPose(Position.MANUAL_RESET);
            pinpoint.update();
        }
        double heading = imu.update();

        drive.update(gamepad1);
        double shotSeconds = intake.update(gamepad1);
        double velocity = updateShooter(shotSeconds);

        telemetry.addData("Distance (in)", "%.2f", Shoot.distance);
        telemetry.addData("Flywheel target / actual (ticks/s)", "%.0f / %.1f", shoot.getTargetVelocity(), velocity);
        telemetry.addData("Board position", "%.3f", board.getPosition());
        addShooterTelemetry();
        showPose();
        telemetry.update();
    }

    private void showPose() {
        telemetry.addData("X / Y (in)", "%.2f / %.2f", Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", "%.1f", Pinpoint.pp.getHeading(AngleUnit.DEGREES));
    }

    protected void addShooterTelemetry() {
        telemetry.addData("Board feed", "%+.3f", board.getFeed());
        telemetry.addData("Turret feed (deg)", "%+.1f", turret.getFeed());
    }

    @Override
    public void stop() {
        drive.stop();
        shoot.stop();
        intake.stop();
        board.restore();
    }
}
