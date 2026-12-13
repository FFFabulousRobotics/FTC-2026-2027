package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.ManualOpMode.ManualIntake;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;

@TeleOp(name = "Shoot Curve Test", group = "Test")
public class ShootCurveTest extends OpMode {
    private final Drive drive = new Drive();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Shoot shoot = new Shoot();
    protected final Board board = new Board();
    protected final ManualIntake intake = new ManualIntake();
    private boolean poseApplied;

    @Override
    public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        shoot.init(hardwareMap);
        shoot.setShootMode(false);
        board.init(hardwareMap);
        intake.init(hardwareMap);
        poseApplied = false;
    }

    protected final boolean updatePosition() {
        if (gamepad1.aWasPressed()) poseApplied = false;
        pinpoint.update();
        if (Pinpoint.pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        if (!poseApplied) {
            pinpoint.setPose(Position.START_POSE_1);
            poseApplied = true;
            pinpoint.update();
        }
        return Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(Pinpoint.pp.getPosX(DistanceUnit.INCH))
                && Double.isFinite(Pinpoint.pp.getPosY(DistanceUnit.INCH));
    }

    @Override
    public void init_loop() {
        telemetry.addLine(updatePosition() ? "START1 已设置，START 后飞轮启动、吸取常开" : "等待 Pinpoint 就绪");
        telemetry.update();
    }

    protected void updateAim() {
        // 单测曲线时不接入云台，由 ShootTurretTest 实现自动对准。
    }

    protected void updateFeedAndBoard() {
        double shotSeconds = intake.update(gamepad1, true);
        board.update(shotSeconds);
    }

    @Override
    public void loop() {
        if (!updatePosition()) {
            drive.stop();
            shoot.updateFixed(0);
            intake.stop();
            board.restore();
            telemetry.addData("等待定位", Pinpoint.pp.getDeviceStatus());
            telemetry.update();
            return;
        }

        drive.update(gamepad1);
        double velocity = shoot.update();
        updateAim();
        updateFeedAndBoard();

        double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);
        telemetry.addData("Goal / Distance (in)", "%s / %.2f",
                Position.getShootTarget(y) == Position.GOAL_1 ? "GOAL1" : "GOAL2", Shoot.distance);
        telemetry.addData("Target / Current velocity (ticks/s)", "%.0f / %.1f", shoot.getTargetVelocity(), velocity);
        telemetry.addData("Board position", "%.3f", board.getPosition());
        telemetry.addData("Heading (deg)", "%.1f", Pinpoint.pp.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        shoot.stop();
        intake.stop();
        board.restore();
    }
}
