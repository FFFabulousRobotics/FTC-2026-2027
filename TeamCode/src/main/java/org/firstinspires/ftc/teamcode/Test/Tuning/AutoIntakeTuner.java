package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/**
 * 从 START1 手动示教取球过程，保存手柄、位姿和机构状态，也可以从当前车位试验往复吸取。
 * 手动驾驶与短距离跟随共用一个 Follower，anchor 是否存在决定当前由哪种模式接管底盘。
 *
 * <p>示教时，操作手先亲自走一遍路线，再从记录中找值得保留的动作。程序不会自动把手柄记录变成比赛路线。
 * START 后先按 X 开始录制，再动摇杆。Y 切取花器，LT 吸取，LB 反转，RB 降低手动驾驶功率。
 *
 * <p>想单独试往复时，把车开到吸取位，松开摇杆后按十字键上。程序把此刻位置复制为 anchor。
 * 各次前后移动都从这个锚点算目标，totalAdvanceIn 是全部周期结束后期望多前进的英寸数。
 * 摇杆接管、LB 或 B 会退出往复。B 停动作、收起取花器，录制会继续到 STOP。
 *
 * <p>在 FIRST 目录找 auto_intake_ 开头的 CSV，按 event 和 phase 对照手柄与位姿。
 * 例如看到 BACK 再到 FORWARD，可以查每次退了多远。球是否真的进仓，要结合现场观察或同一时间的视频。
 *
 * 按下 X 的那一帧也会保存。回放时可从首行的手柄值检查起步前是否已经推杆。
 */
@Configurable
@TeleOp(name = "Auto Intake Tuner", group = "Tuning")
public class AutoIntakeTuner extends OpMode {
    // Panel 调整总净前进量（英寸），每次按十字键上锁定一组。
    // 可在 Panel 修改的全程净前移量（英寸），启动往复时锁存
    public static double totalAdvanceIn = 1.25;
    // 单轮退让距离（英寸）
    private static final double BACK_IN = 2.0;
    // 自动短直线的功率上限
    private static final double ROCK_POWER = 0.20;
    // 复用正式自动的往复次数
    private static final int CYCLES = TimeConstants.INTAKE_ROCK_CYCLES;

    // 入口吸取和内部传送电机
    private final Intake intake = new Intake();
    // 收球时可单独切换的取花器
    private final FlowerTaker flower = new FlowerTaker();
    // 本次示教保持关闭的闸门
    private final Gate gate = new Gate();
    // 手动录制和往复阶段共用的秒表
    private final ElapsedTime clock = new ElapsedTime();
    // 在手柄模式和路径跟随之间切换的底盘控制器
    private Follower follower;
    // 往复开始时保存的位姿副本，空值表示手动驾驶
    private Pose anchor;
    // rockStart 是开始秒数，advance 和 offset 分别是总前移量与当前相对位移（英寸）
    private double rockStart, advance, offset;
    // step 是半周期编号，samples 统计写入的采样行数
    private int step, samples;
    // 记录两台电机当前处于吸取、反转或停止
    private String action;
    // 录制开启后持有的 CSV 缓冲写入器
    private BufferedWriter writer;
    // 保存文件名或文件异常信息
    private String logStatus;
    // 开始录制与上次刷新缓冲区的时间戳（秒）
    private double recordingStart, lastFlush;

    /** 从第一起点创建跟随器并准备闸门、取花器及吸取机构。 */
    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Position.START_POSE_1);
        gate.init(hardwareMap);
        intake.init(hardwareMap);
        flower.init(hardwareMap);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("放在 START1，按 START 后按 X 开始录制，STOP 保存");
        telemetry.addLine("LT 吸取，LB 反吐，Y 取花，RB 慢速，↑ 震荡，B 停止动作");
        telemetry.update();
    }

    /** 启动手动底盘，清除往复锚点，等待 X 键开始记录。 */
    @Override
    public void start() {
        anchor = null;
        logStatus = "待录制，按 X 开始";
        action = "OFF";
        follower.startTeleopDrive(true);
        clock.reset();
    }

    /** 以 now 为时间原点创建本轮 CSV，先写列名，再由 record 追加数据。 */
    private void beginRecording(double now) {
        recordingStart = lastFlush = now;
        samples = 0;
        // 用毫秒时间戳区分同一目录下的多段记录
        File file = new File(AppUtil.FIRST_FOLDER, "auto_intake_" + System.currentTimeMillis() + ".csv");
        try {
            writer = new BufferedWriter(new FileWriter(file));
            writer.write("time_s,x_in,y_in,heading_deg,phase,target_offset_in,intake,flower_down,flower_pos,"
                    + "lx,ly,rx,ry,lt,rt,lb,rb,a,b,x,y,up,down,left,right,ls,rs,start,back,guide,event\n");
            logStatus = file.getName();
        } catch (IOException e) {
            logError(e);
        }
    }

    /** 读取按键边沿并决定底盘控制权，更新机构和位姿后记录当前帧。 */
    @Override
    public void loop() {
        // 同一帧统一使用的秒表读数
        double now = clock.seconds();
        // 只有尚未打开文件时才响应录制按键
        boolean begin = gamepad1.xWasPressed() && writer == null;
        if (begin) beginRecording(now);
        // Y 键本帧是否刚被按下
        boolean toggle = gamepad1.yWasPressed();
        // 十字键上请求开始一次自动往复
        boolean test = gamepad1.dpadUpWasPressed();
        // 摇杆超过阈值表示操作手想接管底盘
        boolean steering = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > 0.15
                || Math.abs(gamepad1.right_stick_x) > 0.15;
        // 停止键、明显的摇杆输入或反转请求会退出往复
        boolean cancel = gamepad1.b || steering || gamepad1.left_bumper;
        // 只在切换动作的帧写入事件名，便于检索 CSV
        String event = begin ? "START" : "";

        if (anchor != null && (cancel || now - rockStart >= TimeConstants.INTAKE_WAIT)) {
            event = cancel ? "CANCEL" : "END";
            anchor = null;
            follower.setTeleOpDrive(0, 0, 0, true);
            follower.startTeleopDrive(true);
        }
        if (gamepad1.b) {
            if (gamepad1.bWasPressed()) event = "STOP_INPUT";
            flower.closetheTaker();
        } else if (toggle) {
            flower.toggle();
        }
        if (test && !cancel && anchor == null && event.isEmpty()) {
            anchor = follower.getPose().copy();
            rockStart = now;
            step = -1;
            advance = Double.isFinite(totalAdvanceIn) ? Math.max(0, totalAdvanceIn) : 1.25;
        }

        if (anchor != null) {
            if (rock(now - rockStart)) event = step == 0 ? "BEGIN" : "TURN";
        } else {
            follower.setMaxPowerScaling(gamepad1.right_bumper ? 0.30 : 0.65);
            if (gamepad1.b) follower.setTeleOpDrive(0, 0, 0, true);
            else follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x, true);
        }
        if (!gamepad1.b && (anchor != null || gamepad1.left_trigger_pressed)) {
            intake.intake();
            action = "IN";
        } else if (!gamepad1.b && gamepad1.left_bumper) {
            intake.kick();
            action = "OUT";
        } else {
            intake.stop();
            action = "OFF";
        }
        flower.update();
        follower.update();
        record(now, event);

        // 跟随器更新后的驾驶站显示位姿
        Pose pose = follower.getPose();
        telemetry.addData("CSV", logStatus);
        telemetry.addData("X / Y / °", "%.2f / %.2f / %.1f", pose.getX(), pose.getY(),
                AngleUnit.normalizeDegrees(Math.toDegrees(pose.getHeading())));
        if (writer != null) telemetry.addData("录制中", "%.1f s / %d 帧", now - recordingStart, samples);
        telemetry.addData("吸取 / 取花", "%s / %s", action, flower.state());
        if (anchor == null) {
            telemetry.addLine("LT 吸取，LB 反吐，Y 取花，RB 慢速，STOP 保存");
            telemetry.addData("↑ 震荡", "净前进 %.2f in，B 停止动作", totalAdvanceIn);
        } else {
            telemetry.addData("震荡", "%d/%d %s，目标 %+.2f in，B 或摇杆取消",
                    step / 2 + 1, CYCLES, step % 2 == 0 ? "退" : "进", offset);
        }
        telemetry.update();
    }

    /**
     * 只在换向时下发短直线。每个目标相对震荡起点计算，避免停车偏差累积。
     * 根据 elapsed 秒计算半周期，方向切换时才提交路径并返回真。
     */
    private boolean rock(double elapsed) {
        // 往复进度，整数部分为完整周期数
        double progress = elapsed / (TimeConstants.INTAKE_WAIT / CYCLES);
        int cycle = (int) progress;
        // 当前是否处于本轮的退让阶段
        boolean back = progress < cycle + TimeConstants.INTAKE_BACK_FRACTION;
        // 一个周期两个编号，和已执行编号相同就保持原路径
        int next = 2 * cycle + (back ? 0 : 1);
        if (next == step) return false;
        step = next;
        offset = back ? cycle * advance / CYCLES - BACK_IN : (cycle + 1) * advance / CYCLES;
        // 用开始往复时的车头角（弧度）固定前进方向
        double h = anchor.getHeading();
        // 在锚点上叠加纵向位移得到场地目标
        Pose target = new Pose(anchor.getX() + offset * Math.cos(h), anchor.getY() + offset * Math.sin(h), h);
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierLine(follower.getPose(), target))
                .setConstantHeadingInterpolation(h).build(), ROCK_POWER, false);
        return true;
    }

    /** 追加本帧各通道和 event 标记。遇到事件或累计半秒时刷新缓冲区。 */
    private void record(double now, String event) {
        if (writer == null) return;
        // 当前采样对应的实测位姿
        Pose p = follower.getPose();
        try {
            // 区分手动、自动后退和自动前进三种运动来源
            String phase = anchor == null ? "MANUAL" : (step % 2 == 0 ? "BACK" : "FORWARD");
            writer.write((now - recordingStart) + "," + p.getX() + "," + p.getY() + ","
                    + AngleUnit.normalizeDegrees(Math.toDegrees(p.getHeading())) + "," + phase + ","
                    + (anchor == null ? 0 : offset) + "," + action + "," + flower.state() + "," + flower.position()
                    + "," + gamepad1.left_stick_x + "," + gamepad1.left_stick_y
                    + "," + gamepad1.right_stick_x + "," + gamepad1.right_stick_y
                    + "," + gamepad1.left_trigger + "," + gamepad1.right_trigger
                    + "," + gamepad1.left_bumper + "," + gamepad1.right_bumper
                    + "," + gamepad1.a + "," + gamepad1.b + "," + gamepad1.x + "," + gamepad1.y
                    + "," + gamepad1.dpad_up + "," + gamepad1.dpad_down + "," + gamepad1.dpad_left
                    + "," + gamepad1.dpad_right + "," + gamepad1.left_stick_button + "," + gamepad1.right_stick_button
                    + "," + gamepad1.start + "," + gamepad1.back + "," + gamepad1.guide + "," + event + "\n");
            samples++;
            if (!event.isEmpty() || now - lastFlush >= 0.5) {
                writer.flush();
                lastFlush = now;
            }
        } catch (IOException e) {
            logError(e);
        }
    }

    /** 记录异常原因并释放写入器，防止后续帧继续写入失效文件。 */
    private void logError(IOException e) {
        logStatus = "录制失败 " + e.getMessage();
        if (writer != null) {
            try { writer.close(); } catch (IOException ignored) { }
            writer = null;
        }
    }

    /** 中断跟随并停机，写入最后的 STOP 事件后关闭文件。 */
    @Override
    public void stop() {
        follower.breakFollowing();
        intake.stop();
        flower.closetheTaker();
        gate.close();
        action = "OFF";
        record(clock.seconds(), "STOP");
        if (writer != null) {
            try { writer.close(); } catch (IOException e) { logError(e); }
            writer = null;
        }
    }
}
