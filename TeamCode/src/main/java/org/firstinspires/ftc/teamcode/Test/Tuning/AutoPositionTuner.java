package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * 用摇杆实测 NewBee 路线的关键位姿，按名称保存到 CSV，方便比较规划值和实车值。
 * 使用 Position 作为对照，每个点可重复记录。内存保留最近一次，CSV 保留追加历史。
 *
 * <p>采一个点的过程是先选名字，再停好车，最后按 A。程序只做记录，不会自己开去参考点。
 * START1 摆车 → 等定位就绪 → 左右十字键选点 → 左摇杆移动、右摇杆转向 → 按住 LB 慢移。
 * X 会把当前位置设成 START1，RB 会设成墙角校准位。只有实际摆到了对应位置才用。
 *
 * <p>屏幕误差是实测减参考，正负号表示偏向哪边。换点前确认名称，避免把预备位误记成吸取位。
 * 同一点按两次 A，内存只显示最新记录，FIRST 目录下 newbee_positions_ 开头的 CSV 会保留两行。
 * 记录不会改写 Position.java。复核重复读数后再更新正式坐标，注意角度写回 Pose 时换成弧度。
 *
 * 切换点名只会换掉参考坐标，车不会自己移动，定位也不会重置。
 */
@TeleOp(name = "Auto Position Tuner", group = "Tuning")
public class AutoPositionTuner extends OpMode {
    /** 驾驶站左右切换的点位顺序，包含双花及 Garden 扩展段 */
    private enum Point {
        // 起点与预装球发射位重合，只记录一次
        START1_SHOOT1(Position.START_POSE_1),
        // 左花接近前的对正点
        FLOWER_1_PRED(Position.FLOWER_1_PRED),
        // 左花吸取时的车身中心
        FLOWER_1_INTAKING(Position.FLOWER_1_INTAKING),
        // 左花返程绕出蜂巢的衔接点
        HIVE_EXIT(Position.HIVE_EXIT),
        // 双花共用的第二发射位
        SHOOT_2(Position.SHOOT_2),
        // 前方花的预备点
        FLOWER_2_PRED(Position.FLOWER_2_PRED),
        // 前方花的吸取点
        FLOWER_2_INTAKING(Position.FLOWER_2_INTAKING),
        // 正式自动第一停车点
        PARK(Position.PARK),
        // 地面取球预备点
        GARDEN_PRED(Position.GARDEN_PRED),
        // 地面取球终点
        GARDEN_INTAKING(Position.GARDEN_INTAKING),
        // 回到第一发射位前的衔接点
        SHOOT_1_PRE(Position.SHOOT_1_PRE);

        // 该名称在 Position 中对应的参考位姿
        final Pose target;

        /** 将菜单项与参考点 target 关联起来。 */
        Point(Pose target) {
            this.target = target;
        }
    }

    // 手动移动到实测位置的底盘
    private final Drive drive = new Drive();
    // 提供实际坐标和航向
    private final Pinpoint pinpoint = new Pinpoint();
    // 以枚举声明顺序遍历的点位数组
    private final Point[] points = Point.values();
    // 与 points 下标对应的最后一次记录，空值表示尚未测量
    private final Pose[] saved = new Pose[points.length];
    // 当前选中点在数组中的下标
    private int index;
    // 定位是否已写入 START1
    private boolean initialized;
    // 本次测试对应的 CSV 路径
    private File log;
    // 最近一次记录结果或操作提示
    private String status;

    /** 重置定位和点位缓存，为本次测量分配新文件名。 */
    @Override
    public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        Pinpoint.pp.resetPosAndIMU();
        initialized = false;
        index = 0;
        java.util.Arrays.fill(saved, null);
        log = new File(AppUtil.FIRST_FOLDER, "newbee_positions_" + System.currentTimeMillis() + ".csv");
        status = "A 记录当前实测位姿";
        telemetry.setMsTransmissionInterval(100);
    }

    /** 刷新定位，首次就绪时写入 START1，返回本帧是否可以测量。 */
    private boolean updatePose() {
        pinpoint.update();
        if (Pinpoint.pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        if (!initialized) {
            pinpoint.setPose(Position.START_POSE_1);
            initialized = true;
            pinpoint.update();
        }
        return true;
    }

    /** 在初始化阶段显示校准准备情况。 */
    @Override
    public void init_loop() {
        telemetry.addLine(updatePose() ? "START1 已设置" : "在 START1 保持静止，等待校准");
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        telemetry.addLine("左杆平移，右杆转向，按住 LB 慢速");
        telemetry.addLine("十字键左右选点，A 记录，X 重置 START1，RB 左上角校准");
        telemetry.update();
    }

    /** 处理起点复位、慢速移动、点位切换和 A 键保存，展示实测值减参考值的偏差。 */
    @Override
    public void loop() {
        if (!updatePose()) {
            drive.stop();
            telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
            telemetry.update();
            return;
        }

        if (gamepad1.xWasPressed()) {
            pinpoint.setPose(Position.START_POSE_1);
            pinpoint.update();
        } else if (gamepad1.rightBumperWasPressed()) {
            pinpoint.setPose(Position.MANUAL_RESET);
            pinpoint.update();
        }
        drive.update(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                gamepad1.left_bumper ? 0.35 : 0.65);

        // 向右加一，向左减一，通过取模循环浏览
        int step = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        index = (index + step + points.length) % points.length;
        // 当前准备记录的点名
        Point point = points[index];
        // 规划位姿，作为误差计算基准
        Pose target = point.target;
        // 从设备读取的独立位姿快照，坐标为英寸、航向为弧度
        Pose actual = new Pose(Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH),
                Pinpoint.pp.getHeading(AngleUnit.RADIANS));
        if (gamepad1.aWasPressed()) record(point, actual);

        telemetry.addData("选点 ← →", "%d/%d  %s", index + 1, points.length, point);
        telemetry.addData("目标 X/Y/角度", format(target));
        telemetry.addData("实测 X/Y/角度", format(actual));
        telemetry.addData("实测 − 目标", "%+.2f / %+.2f in / %+.1f°",
                actual.getX() - target.getX(), actual.getY() - target.getY(),
                AngleUnit.normalizeDegrees(Math.toDegrees(actual.getHeading() - target.getHeading())));
        telemetry.addData("本点上次记录", saved[index] == null ? "未记录" : format(saved[index]));
        telemetry.addLine(status);
        telemetry.addLine("LB 慢速 · A 记录 · X 重置 START1 · RB 左上角校准");
        telemetry.update();
    }

    /** 将 pose 格式化为英寸和归一化角度字符串。 */
    private static String format(Pose pose) {
        return String.format(Locale.US, "%.2f / %.2f in / %.1f°",
                pose.getX(), pose.getY(), AngleUnit.normalizeDegrees(Math.toDegrees(pose.getHeading())));
    }

    /** 将 actual 存入当前点位缓存，并把点名、实测值和参考值追加到文件。 */
    private void record(Point point, Pose actual) {
        saved[index] = actual;
        // 每次按 A 以追加模式打开，写完立即关闭
        try (FileWriter writer = new FileWriter(log, true)) {
            if (log.length() == 0) writer.write("point,x_in,y_in,heading_deg,target_x_in,target_y_in,target_heading_deg\n");
            writer.write(String.format(Locale.US, "%s,%.4f,%.4f,%.3f,%.4f,%.4f,%.3f%n",
                    point, actual.getX(), actual.getY(), AngleUnit.normalizeDegrees(Math.toDegrees(actual.getHeading())),
                    point.target.getX(), point.target.getY(), AngleUnit.normalizeDegrees(Math.toDegrees(point.target.getHeading()))));
            status = "已记录 " + point + " · " + log.getName();
        } catch (IOException e) {
            status = "仅本次保留，CSV 写入失败 " + e.getMessage();
        }
    }

    /** 退出测量时停止四轮。 */
    @Override
    public void stop() {
        drive.stop();
    }
}
