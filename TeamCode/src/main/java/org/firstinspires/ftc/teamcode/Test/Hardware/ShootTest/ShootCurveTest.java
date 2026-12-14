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

/**
 * 从 START1 验证距离与飞轮、背板的对应关系，默认不控制云台，保留驾驶和连续吸取。
 * 作为曲线单测、云台联调和补偿调参的公共流程。子类只需替换瞄准或送球板位更新。
 *
 * <p>车按 START1 摆好，等驾驶站确认定位后再开始。A 会重新把当前车位写成 START1，回到起点再按。
 * START 后飞轮随距离更新，吸取常开。用摇杆换位置，停稳后对照 Goal、Distance、Target、Current 和板位。
 *
 * <p>一次循环先更新定位，再查转速曲线，最后调用 updateAim() 与 updateFeedAndBoard()。
 * 前一个方法在这里留空，所以车身要自己对正。后一个方法把开闸秒数交给 Board，开闸期间板位可能变化。
 * 验曲线请记录开闸前的板位。想把云台也算进去换 ShootTurretTest，重新采标定点则看 ShootBoardCurveFit。
 */
@TeleOp(name = "Shoot Curve Test", group = "Test")
public class ShootCurveTest extends OpMode {
    // 手动移动底盘以改变实测距离
    private final Drive drive = new Drive();
    // 提供场地坐标并负责 A 键重新设定起点
    private final Pinpoint pinpoint = new Pinpoint();
    // 关闭移动预判后按实际距离查表
    private final Shoot shoot = new Shoot();
    // 应用标定板位及送球阶段的补偿
    protected final Board board = new Board();
    // 按连续吸取模式运行的手动机构控制
    protected final ManualIntake intake = new ManualIntake();
    // START1 是否已成功写入，A 键可清除此标志
    private boolean poseApplied;

    /** 初始化底盘和相关机构，等待定位设备就绪后再写入起点。 */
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

    /** 刷新定位，按 A 重新应用 START1。仅设备就绪且两轴坐标有限时返回真。 */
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

    /** 在启动前显示定位是否完成以及启动后会运行的机构。 */
    @Override
    public void init_loop() {
        telemetry.addLine(updatePosition() ? "START1 已设置，START 后飞轮启动、吸取常开" : "等待 Pinpoint 就绪");
        telemetry.update();
    }

    /** 预留给联调子类的每帧瞄准操作，曲线单测留空。 */
    protected void updateAim() {
        // 单测曲线时不接入云台，由 ShootTurretTest 实现自动对准。
    }

    /** 更新连续吸取模式并用闸门时间刷新板位。 */
    protected void updateFeedAndBoard() {
        // 自开闸起经过的秒数，传给背板以同步补偿
        double shotSeconds = intake.update(gamepad1, true);
        board.update(shotSeconds);
    }

    /** 定位有效时依次刷新底盘、飞轮、瞄准和送球，否则暂停输出并恢复板位。 */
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
        // 编码器实测速度（ticks/s），与目标值分开显示
        double velocity = shoot.update();
        updateAim();
        updateFeedAndBoard();

        // 用于确定当前目标名称的场地纵坐标（英寸）
        double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);
        telemetry.addData("Goal / Distance (in)", "%s / %.2f",
                Position.getShootTarget(y) == Position.GOAL_1 ? "GOAL1" : "GOAL2", Shoot.distance);
        telemetry.addData("Target / Current velocity (ticks/s)", "%.0f / %.1f", shoot.getTargetVelocity(), velocity);
        telemetry.addData("Board position", "%.3f", board.getPosition());
        telemetry.addData("Heading (deg)", "%.1f", Pinpoint.pp.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    /** 停止底盘、飞轮与吸取，撤销临时板位补偿。 */
    @Override
    public void stop() {
        drive.stop();
        shoot.stop();
        intake.stop();
        board.restore();
    }
}
