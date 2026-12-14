package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Turret;

/**
 * 从 START1 手动驾驶并观察云台随场地位置和航向的变化。
 * 单独验证定位到云台指令的转换，不启动飞轮和吸取。
 *
 * <p>按 START1 摆车，等定位完成后用摇杆改变位置或原地转向。这里不需要球。
 * updatePosition() 更新车身坐标 → Turret.update() 按所在半场选择目标 → 显示有效性、目标角和公共舵机位置。
 *
 * <p>第一次看结果时先原地不动，核对 X、Y、Heading，再看 Has target。
 * 车身转了而位置几乎不变时，相对目标角通常也应变化。若一直偏同一个角度，继续检查起始航向和机械零位。
 * Has target 表示计算得到可用指令，程序没有摄像头反馈来判断是否真正对准。
 */
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends OpMode {

    // 用摇杆改变车身位置和朝向
    private final Drive drive = new Drive();
    // 获取车身中心坐标和航向
    private final Pinpoint pinpoint = new Pinpoint();
    // 更新双舵机并提供指令角诊断
    private final Turret turret = new Turret();
    // 防止连续写入起点导致里程计移动量被覆盖
    private boolean poseApplied;

    /** 初始化底盘、定位与云台，标记起点待写入。 */
    @Override
    public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        turret.init(hardwareMap);
        poseApplied = false;
    }

    /** 等待定位就绪后设置一次 START1，随后只刷新位姿。 */
    private void updatePosition() {
        pinpoint.update();
        if (!poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPose(Position.START_POSE_1);
            poseApplied = true;
            pinpoint.update();
        }
    }

    /** 在 INIT 期间预先准备定位并显示状态。 */
    @Override
    public void init_loop() {
        updatePosition();
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        telemetry.addLine(poseApplied ? "START1 已设置" : "等待 Pinpoint 就绪");
        telemetry.update();
    }

    /** 起点应用后允许驾驶，每帧刷新瞄准结果和定位遥测。 */
    @Override
    public void loop() {
        updatePosition();
        if (poseApplied) drive.update(gamepad1);
        // 本帧瞄准结果，包含有效性和目标相对角
        Turret.AimResult aim = turret.update();

        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        telemetry.addData("X / Y / Heading", "%.2f in / %.2f in / %.1f°",
                Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH),
                Pinpoint.pp.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Has target", aim.hasTarget);
        telemetry.addData("目标角 / 舵机基准位置", "%+.2f° / %.4f",
                aim.targetTurretAngleDeg, turret.getLastServoPosition());
        telemetry.update();
    }

    /** 结束时停止底盘。 */
    @Override
    public void stop() {
        drive.stop();
    }
}
