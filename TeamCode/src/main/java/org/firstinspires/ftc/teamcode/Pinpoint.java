package org.firstinspires.ftc.teamcode;

import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Pinpoint 里程计共享入口，负责安装参数、场地坐标写入以及自动与手动之间的一次性位置交接。
 * 位置统一使用英寸。封装对设备的配置和刷新，使上层程序能区分独立测试与接续自动两种启动方式。
 *
 * <p>这里有两种容易混淆的动作。update() 从里程计读一帧数据，setPose() 则告诉里程计车现在在哪里。
 * 只要每帧都写起点，车虽然在地面移动，程序看到的坐标也会不断被拉回去。
 *
 * <p>从自动接到手动
 *   自动 stop() → recordAutoPose() 保存最后位姿副本 → 手动 initForManual() 取走并删除记录。
 *   没有记录时会重置设备，等 READY 后由 ManualOpMode 写 START1。下一次初始化不能重复取走同一条记录。
 *   正式自动还会通过 Pedro 的定位器获得 pp，两个模块要读同一个设备。
 *
 * <p>核对定位可用 PinpointPositionTuner。先只推前后，再只推左右，最后原地转圈。
 * 方向反了查编码器方向，原地转圈位置跟着漂则检查里程轮偏移和实际安装。别把毫米数直接填进英寸配置。
 *
 * 直接调用 init() 只配置设备、清除待交接记录。initForManual() 在没有记录时还会重置位置和 IMU。
 */
public class Pinpoint {
    // SDK blackboard 中保存自动结束位姿的专用键
    private static final String AUTO_POSE = Pinpoint.class.getName() + ".autoPose";
    // 各机构共享的设备句柄，使用前须完成初始化
    public static GoBildaPinpointDriver pp;
    // 本机 PP 参数只在这里配置；Pedro 和直接读取 PP 的模块共用。
    // 两个里程轮相对车身的偏移、计数方向与分辨率，横轮偏移由毫米换算为英寸
    public static final PinpointConstants config = new PinpointConstants()
            .hardwareMapName("pp")
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(0.0)
            .strafePodX(-86.0 / 25.4)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

    /**
     * 自动 STOP 时保存最后一次 Follower 实测位姿，供下一次手动 INIT 取走。
     * 检查 pose 各分量是否有限，存入副本以免后续定位更新改写终点。
     */
    public static void recordAutoPose(Pose pose) {
        if (pose != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
                && Double.isFinite(pose.getHeading())) {
            OpMode.blackboard.put(AUTO_POSE, pose.copy());
        }
    }

    /** 删除待交接记录，防止新一轮自动或测试沿用旧位置。 */
    public static void clearAutoPose() {
        OpMode.blackboard.remove(AUTO_POSE);
    }

    /**
     * 从共享区取出并移除位姿，返回空值时由调用者在设备就绪后写入起点。
     * 手动接收前一轮自动的位姿。没有自动记录时静止校准，等待 READY 后再设起点。
     */
    public Pose initForManual(HardwareMap hardwareMap) {
        // 一次性消费上轮自动记录，后续启动不能重复使用
        Pose autoPose = (Pose) OpMode.blackboard.remove(AUTO_POSE);
        configure(hardwareMap);
        if (autoPose == null) pp.resetPosAndIMU();
        return autoPose;
    }

    /** 独立测试入口，清除交接记录后绑定设备。 */
    public void init(HardwareMap hardwareMap) {
        clearAutoPose();
        configure(hardwareMap);
    }

    /** 按共享参数设置两轴偏移、计数方向及里程轮规格。 */
    private void configure(HardwareMap hardwareMap) {
        pp = hardwareMap.get(GoBildaPinpointDriver.class, config.hardwareMapName);
        pp.setOffsets(config.forwardPodY, config.strafePodX, config.distanceUnit);
        pp.setEncoderDirections(config.forwardEncoderDirection, config.strafeEncoderDirection);
        pp.setEncoderResolution(config.encoderResolution);
    }

    /** 把 Pedro 的 pose 转为 SDK 位姿，保持英寸坐标和弧度航向。 */
    public void setPose(Pose pose) {
        pp.setPosition(new Pose2D(DistanceUnit.INCH, pose.getX(), pose.getY(),
                AngleUnit.RADIANS, pose.getHeading()));
    }

    /** 刷新设备缓存，同一轮内其余机构直接使用此读数。 */
    public void update() {
        pp.update();
    }
}
