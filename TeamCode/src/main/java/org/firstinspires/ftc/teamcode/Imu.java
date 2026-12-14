package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * 读取 Control Hub 自带 IMU 的偏航角，并提供独立的车头零点重设操作。
 * 按实际安装方向初始化 SDK 的 IMU。这里的相对偏航与 Pinpoint 场地位姿分别管理。
 *
 * <p>IMU 可以理解为车上的方向传感器。这里读 yaw，也就是从上往下看，车身相对零点转了多少。
 * 初始化时必须告诉 SDK 控制盒怎么装。Logo 朝左、USB 朝上描述的是实体安装，不能按场地图的左右填写。
 *
 * <p>init() 配好朝向 → update() 取当前偏航（弧度）→ resetFront() 把此刻方向当作新零点。
 * 转四分之一圈的读数绝对值约为 1.57。想和驾驶站上的度数比较，先用 Math.toDegrees 转换。
 * ManualOpMode 中的场地航向显示来自 Pinpoint。若要校准场地位置，请沿 RB 的 setPose 调用查看。
 */
public class Imu {

    // 从配置名 imu 取得的惯性测量单元
    private IMU imu;

    /** 根据 Hub 标志面和 USB 口的朝向建立传感器到车身的变换。 */
    public void init(HardwareMap hardwareMap) {
        imu = hardwareMap.get(IMU.class, "imu");

        // 标志朝车身左侧，USB 口朝上，安装改变时需要一起核对
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );

        imu.initialize(new IMU.Parameters(orientation));
    }

    /** 返回相对当前零点的车身偏航角，单位为弧度。 */
    public double update() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /** 把当前朝向设为 IMU 的零度，不写入 Pinpoint 位姿。 */
    public void resetFront() {
        imu.resetYaw();
    }
}
