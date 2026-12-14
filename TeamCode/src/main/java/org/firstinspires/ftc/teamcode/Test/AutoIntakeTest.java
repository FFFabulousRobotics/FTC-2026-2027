package org.firstinspires.ftc.teamcode.Test;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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
 * 单独复现左墙花取球测试，按实测路线进入、退让、再次前进和补推，并保存 CSV 供回放分析。
 * 测试只覆盖底盘、取花器、闸门和吸取，路线中的停留按时间判定，日志不含实际入球数量。
 *
 * <p>先看 start() 和 loop() 里的 switch。这里把一次成功示教拆成几段可重复的动作，使用自己的实测点。
 * 从 START1 出发 → 到 PRE 放下取花器 → 接触花朵先短暂反转 → 持续吸入。
 * 再退到 BACK，等球落稳 → 去 FORWARD → 短停后补推到 PUSH → 退出到 EXIT 才收起。
 *
 * <p>前两段曲线在 init() 构建，后面的短直线从实测位置起步。改最后的补推距离先找 PUSH，改等待时间看对应分支。
 * 每次启动会在 FIRST 目录创建 left_flower_test_ 开头的 CSV。把 time_s 和 state 对上视频，能看出在哪一段漏球。
 * 如果提示记录失败，测试仍会继续行驶。正式 NewBee 的往复逻辑是另一套实现，实测结论需要再核对。
 *
 * 本次复现采用的原始示教记录是 auto_intake_1797127365620.csv。
 */
@Autonomous(name = "Auto Intake Test", group = "Test")
public class AutoIntakeTest extends OpMode {
    /** 区分跟随中的运动段与按计时结束的停留段，DONE 后只显示结果 */
    private enum State {
        TO_PRE, LOWER, APPROACH, KICK, COLLECT, BACK, SETTLE, FORWARD, PAUSE, PUSH, FINISH, EXIT, DONE
    }

    // 单位为英寸。保留手动后退、再进时的少量横移，补推用最深点而非回弹后的位置。
    // 到达后展开取花器的预备位
    private static final Pose PRE = new Pose(25.36, 43.48, Math.toRadians(181.34));
    // 接触花朵后开始反转的位姿
    private static final Pose CONTACT = new Pose(14.16, 45.52, Math.toRadians(179.37));
    // 首轮吸取结束后的后退点
    private static final Pose BACK = new Pose(17.73, 46.10, Math.toRadians(178.99));
    // 退让后再次靠近花朵的位置
    private static final Pose FORWARD = new Pose(14.84, 45.00, Math.toRadians(179.07));
    // 最后一次补推的终点
    private static final Pose PUSH = new Pose(13.63, 44.95, Math.toRadians(178.42));
    // 吸取结束后退出并停车的位置
    private static final Pose EXIT = new Pose(19.52, 47.26, Math.toRadians(177.52));
    // 后退、再进、补推及退出直线使用的功率上限
    private static final double ROCK_POWER = 0.20;

    // 执行接触后的短时反转及连续吸入
    private final Intake intake = new Intake();
    // 在预备位展开、退出完成后收起的取花器
    private final FlowerTaker flower = new FlowerTaker();
    // 测试期间维持关闭的送球闸门
    private final Gate gate = new Gate();
    // 从 START 起累计的秒表，日志和动作共用时间轴
    private final ElapsedTime clock = new ElapsedTime();
    // 跟随预建曲线并提供每段实际起点
    private Follower follower;
    // toPre 连接起点与预备点，approach 连接预备点与接触点
    private PathChain toPre, approach;
    // 当前动作及日志阶段名
    private State state;
    // 进入当前动作时的秒表读数
    private double entered;
    // 按帧写入的轨迹记录器，关闭后置空
    private BufferedWriter log;
    // 当前文件名或最近一次文件错误
    private String logStatus;

    /** 在 START1 绑定机构，构建离开起点、斜向对正和低速接触三部分路线。 */
    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        // 记录时的参考起点，保持与正式路线一致
        Pose start = Position.START_POSE_1;
        follower.setStartingPose(start);
        gate.init(hardwareMap);
        intake.init(hardwareMap);
        flower.init(hardwareMap);

        // 先离底墙，再连续左转。用曲线代替手动停车转向和反复横移对正。
        // 先沿初始朝向离开边界再转弯
        Pose clear = new Pose(start.getX(), 17, start.getHeading());
        // 斜向衔接点，将朝向逐渐转向左花
        Pose diagonal = new Pose(49, 28.35, Math.toRadians(153));
        toPre = follower.pathBuilder()
                .addPath(new BezierLine(start, clear))
                .setConstantHeadingInterpolation(start.getHeading())
                .addPath(new BezierCurve(clear, new Pose(start.getX(), 23.5), new Pose(55, 25.3), diagonal))
                .setLinearHeadingInterpolation(clear.getHeading(), diagonal.getHeading())
                .addPath(new BezierCurve(diagonal, new Pose(37, 34.45), new Pose(31, 37.4),
                        new Pose(29, 43.48), PRE))
                .setLinearHeadingInterpolation(diagonal.getHeading(), PRE.getHeading())
                .build();
        approach = follower.pathBuilder()
                .addPath(new BezierCurve(PRE, new Pose(19, 43.48), new Pose(16.5, 45.52), CONTACT))
                .setLinearHeadingInterpolation(PRE.getHeading(), CONTACT.getHeading())
                .build();
        telemetry.addLine("START1 → 左花实吸 → 补推 → 退出停车");
        telemetry.update();
    }

    /** 新建带时间戳的日志并启动第一段，文件创建失败也允许路线继续。 */
    @Override
    public void start() {
        // 在 FIRST 目录中区分每轮测试，避免覆盖前次采样
        File file = new File(AppUtil.FIRST_FOLDER, "left_flower_test_" + System.currentTimeMillis() + ".csv");
        try {
            log = new BufferedWriter(new FileWriter(file));
            log.write("time_s,x_in,y_in,heading_deg,state,flower_pos\n");
            logStatus = file.getName();
        } catch (IOException e) {
            closeLog();
            logStatus = "无法记录 " + e.getMessage();
        }
        clock.reset();
        follower.followPath(toPre, 0.55, true);
        enter(State.TO_PRE);
    }

    /** 切换为 next 并记录进入时刻，保持全程时钟连续。 */
    private void enter(State next) {
        state = next;
        entered = clock.seconds();
    }

    /** 从当前位置直行到 target 并切换到 next，hold 决定终点是否保持。 */
    private void move(State next, Pose target, boolean hold) {
        // 从实测位置开始，避免把上一段的理想终点当作实际起点
        Pose from = follower.getPose();
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierLine(from, target))
                .setLinearHeadingInterpolation(from.getHeading(), target.getHeading())
                .build(), ROCK_POWER, hold);
        enter(next);
    }

    /** 根据 Follower 忙闲和停留秒数推进测试，每帧记录位姿、状态与取花器指令。 */
    @Override
    public void loop() {
        follower.update();
        flower.update();
        // 当前阶段耗时（秒），切换后重新从零计
        double dt = clock.seconds() - entered;
        switch (state) {
            case TO_PRE:
                if (!follower.isBusy()) {
                    flower.opentheTaker();
                    enter(State.LOWER);
                }
                break;
            case LOWER:
                if (dt >= 0.40) {
                    follower.followPath(approach, 0.30, true);
                    enter(State.APPROACH);
                }
                break;
            case APPROACH:
                if (!follower.isBusy()) {
                    intake.kick();
                    enter(State.KICK);
                }
                break;
            case KICK:
                if (dt >= TimeConstants.KICK_WAIT) {
                    intake.intake();
                    enter(State.COLLECT);
                }
                break;
            case COLLECT:
                if (dt >= 1.50) move(State.BACK, BACK, true);
                break;
            case BACK:
                if (!follower.isBusy()) enter(State.SETTLE);
                break;
            case SETTLE:
                if (dt >= 0.45) move(State.FORWARD, FORWARD, true);
                break;
            case FORWARD:
                if (!follower.isBusy()) enter(State.PAUSE);
                break;
            case PAUSE:
                // 到达最深点后松开底盘，允许像手动时一样回弹。
                if (dt >= 0.25) move(State.PUSH, PUSH, false);
                break;
            case PUSH:
                if (!follower.isBusy()) enter(State.FINISH);
                break;
            case FINISH:
                if (dt >= 0.50) {
                    intake.stop();
                    move(State.EXIT, EXIT, false);
                }
                break;
            case EXIT:
                if (!follower.isBusy()) {
                    flower.closetheTaker();
                    enter(State.DONE);
                }
                break;
            case DONE:
                break;
        }

        // 本帧实际位姿，日志和遥测使用同一个样本
        Pose p = follower.getPose();
        // 将弧度转为归一化角度，便于与驾驶站读数对照
        double heading = AngleUnit.normalizeDegrees(Math.toDegrees(p.getHeading()));
        // 从测试开始算起的秒数，作为 CSV 时间列
        double now = clock.seconds();
        if (log != null) {
            try {
                log.write(now + "," + p.getX() + "," + p.getY() + "," + heading + "," + state
                        + "," + flower.position() + "\n");
            } catch (IOException e) {
                closeLog();
                logStatus = "记录中断 " + e.getMessage();
            }
            if (state == State.DONE) closeLog();
        }
        telemetry.addData("State", "%s  %.2f s", state, now - entered);
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°", p.getX(), p.getY(), heading);
        telemetry.addData("CSV", logStatus);
        telemetry.update();
    }

    /** 关闭并释放记录器，重复调用时不再写文件，保存异常留在遥测中。 */
    private void closeLog() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException e) {
            logStatus = "保存失败 " + e.getMessage();
        }
        log = null;
    }

    /** 中断路径、停转吸取、收起机构并保存尚未写出的日志。 */
    @Override
    public void stop() {
        follower.breakFollowing();
        intake.stop();
        flower.closetheTaker();
        gate.close();
        closeLog();
    }
}
