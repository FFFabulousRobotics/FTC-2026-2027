package org.firstinspires.ftc.teamcode.Auto.Basic;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * 从第二起点直接停车。全程只控制底盘，并把最后一次定位留给手动阶段。
 * 固定起始航向的单段停车自动，适合单独验证 START2 到 PARK2 的位置关系。
 *
 * <p>第一次读自动程序，先从这条直线看起。init 只是把路线画好，按 START 才交给底盘执行。
 * start() → followPath(park) 下发一次任务
 * loop() → follower.update() 持续更新位置和轮子输出 → isBusy() 显示进度
 * stop() → recordAutoPose() 把最后读到的位置留给手动
 *
 * <p>改停车位置去 Position.PARK_2，改这段的功率上限看 MAX_POWER。
 * 车要按 START_POSE_2 的朝向摆好。起点写错时，车上的坐标和地面实际位置会一起错开。
 * DONE 只说明跟随器结束了任务，能否压线要对照车身边缘实测。
 *
 * START2 出发时车头朝右，沿斜线离开左墙，整段保持起步航向。
 */
@Configurable
@Autonomous(name = "ShabbyAuto", group = "Auto")
public class ShabbyAuto extends OpMode {
    // 传给 Follower 的功率上限，作用于整条直线
    public static double MAX_POWER = 0.30;
    // 管理底盘输出及定位更新的 Pedro 跟随器
    private Follower follower;
    // 初始化时生成、按 START 后才执行的直线路径
    private PathChain park;
    // 最近一帧的场地位姿，未运行 loop 时为空
    private Pose lastPose;

    /** 以第二起点初始化定位，并用起点航向构建停车直线。 */
    @Override
    public void init() {
        lastPose = null;
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Position.START_POSE_2);
        park = follower.pathBuilder()
                .addPath(new BezierLine(Position.START_POSE_2, Position.PARK_2))
                .setConstantHeadingInterpolation(Position.START_POSE_2.getHeading())
                .build();
    }

    /** 启动路径，结束后不要求继续锁定终点。 */
    @Override
    public void start() {
        follower.followPath(park, MAX_POWER, false);
    }

    /** 刷新跟随器，保存位姿并在驾驶站显示运行状态和角度制航向。 */
    @Override
    public void loop() {
        follower.update();
        lastPose = follower.getPose();
        telemetry.addData("State", follower.isBusy() ? "START2 → PARK2" : "DONE");
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°",
                lastPose.getX(), lastPose.getY(), Math.toDegrees(lastPose.getHeading()));
        telemetry.update();
    }

    /** 中断跟随，将最后一次有效采样交给 Pinpoint 处理。 */
    @Override
    public void stop() {
        follower.breakFollowing();
        Pinpoint.recordAutoPose(lastPose);
    }
}
