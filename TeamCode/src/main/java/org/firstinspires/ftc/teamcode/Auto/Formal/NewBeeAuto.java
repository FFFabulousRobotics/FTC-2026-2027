package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathBuilder;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * NewBee 比赛自动的公共状态机，串联预热、发射、反转、取球、返程和停车。子类可复用时序并替换路径。
 * 默认完成预装球和两处花朵三轮发射。每次 loop 更新一次定位，按路径完成状态或本阶段计时切换动作。
 *
 * <p>从 loop() 里的 switch 开始读。状态就是机器人眼下正在做的事，每轮循环只处理当前分支。
 * enter() 同时换状态、清计时。比如开闸后进入 SHOOT，dt 就从开闸这一刻重新计算。
 *
 * <p>一次完整取球循环
 *   WARMUP → SHOOT_PRE → SHOOT → KICK，第一轮先发预装球。
 *   TO_PRE → PRE，到预备点才展开取花器并启动吸取。
 *   INTAKING → COLLECT，驶入吸取位，再由 rockIntake() 按时间切换前进和后退。
 *   TO_SHOOT → SHOOT_PRE，先从实际停点退出来，再接下一段曲线。
 *   最后一轮 KICK 结束后进入 PARK → DONE，不再取球。
 *
 * <p>改点位找 Position，改动作等多久找 TimeConstants，改路径形状找 toPickup、toShoot 和 toPark。
 * 判断卡在哪一步先看 State。运动段看 follower.isBusy()，停留段看 timer，别在 loop 中加长时间休眠。
 * 先用 AutoTest 核对路线。它仍会移动底盘，但没有实际开闸、取球和飞轮预热，整场用时要再实测。
 */
@Autonomous(name = "NewBeeAuto", group = "Auto")
public class NewBeeAuto extends OpMode {
    // TO_PRE 和 TO_SHOOT 等待路径结束，PRE 和 SHOOT_PRE 表示到位后的等待，COLLECT 负责往复吸取。
    private enum State { WARMUP, SHOOT_PRE, SHOOT, KICK, TO_PRE, PRE, INTAKING, COLLECT, TO_SHOOT, PARK, DONE }

    // 当前唯一的路径跟随器，子类也通过它提交路径
    protected Follower follower;
    // 刚更新的实际位姿，作为往复、退出路径的起点和手动接续位置
    private Pose lastPose;
    // 根据距离更新飞轮目标，自动阶段关闭移动预判
    private final Shoot shoot = new Shoot();
    // 按当前定位更新云台指令
    private final Turret turret = new Turret();
    // 随距离调节板位，仅在开闸期间传入补偿时间
    private final Board board = new Board();
    // 控制吸入、送球和反转的两台电机
    private final Intake intake = new Intake();
    // 取花时展开的机构，Garden 路线保持收起
    private final FlowerTaker flowerTaker = new FlowerTaker();
    // 隔开储球区和送球通道的闸门
    private final Gate gate = new Gate();
    // 进入新状态时清零，所有阶段共用同一只计时器
    private final ElapsedTime timer = new ElapsedTime();

    // 第二发射位附近的曲线控制点，返程时第二个使用
    private static final Pose TURN_1 = new Pose(58, 109);
    // 第二朵花附近的曲线控制点，返程时第一个使用
    private static final Pose TURN_2 = new Pose(47.17, 109);
    // 绕花及返程路径的初始功率上限
    private static final double TURN_POWER = 0.45;
    // 从预备点进入吸取点的直线功率上限
    private static final double INTAKE_POWER = 0.30;
    // 吸取期间短距离往复的功率上限
    private static final double ROCK_POWER = 0.20;
    // 每轮后退目标相对本轮起点的距离，单位为英寸
    private static final double ROCK_BACK_IN = 2.0;
    // 所有往复周期合计的净前进目标，单位为英寸
    private static final double ROCK_TOTAL_ADVANCE_IN = 0.75;
    // 上次下发的半周期编号，初次进入时用负值强制生成路径
    private int rockStep;
    // 决定本轮循环应处理的动作分支
    private State state;
    // 已结束的开闸次数，包含预装球
    private int shots;
    // pre 为本轮预备点，taking 为往复动作的参考吸取点
    private Pose pre, taking;
    // 当前取球点是否需要展开取花器
    private boolean useFlowerTaker;
    // 为真时只验证路线和时序，跳过机构初始化及输出
    private final boolean pathOnly;

    /** 驾驶站注册使用的无参入口，启用完整机构。 */
    public NewBeeAuto() {
        this(false);
    }

    /** pathOnly 为真时供 AutoTest 复用同一条路线。 */
    protected NewBeeAuto(boolean pathOnly) {
        this.pathOnly = pathOnly;
    }

    /** 重置轮次和起点。完整模式复用跟随器的 Pinpoint，避免两套定位分别重置。 */
    @Override
    public void init() {
        lastPose = null;
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Position.START_POSE_1);
        if (!pathOnly) {
            // 发射机构读取 Follower 本轮更新的同一个 Pinpoint。
            Pinpoint.pp = ((PinpointLocalizer) follower.getPoseTracker().getLocalizer()).getPinpoint();
            gate.init(hardwareMap);
            intake.init(hardwareMap);
            flowerTaker.init(hardwareMap);
            shoot.init(hardwareMap);
            shoot.setShootMode(false);
            board.init(hardwareMap);
            turret.init(hardwareMap);
        }
        shots = 0;
        telemetry.addLine(pathOnly ? "START1 · 仅跑双花路径" : "START1 · 预装球起步");
        telemetry.update();
    }

    /** 完整模式先预热，仅跑路径时直接进入发射前等待。 */
    @Override
    public void start() {
        // START1 与 SHOOT1 重合。
        enter(pathOnly ? State.SHOOT_PRE : State.WARMUP);
    }

    /** 切换到 next 并重置阶段时间，使下一段等待从零开始。 */
    private void enter(State next) {
        state = next;
        timer.reset();
    }

    /** 先读取当前位姿及机构状态，再推进一个状态分支。最后一轮反转结束后直接停车。 */
    @Override
    public void loop() {
        follower.update();
        lastPose = follower.getPose();
        // 当前阶段经过的秒数，并非两次循环的间隔
        double dt = timer.seconds();
        if (!pathOnly && shots < totalShots()) {
            // 本次读取的飞轮速度，单位为 ticks/s，供驾驶站与目标比较
            double velocity = shoot.update();
            board.update(state == State.SHOOT ? dt : 0.0);
            flowerTaker.update();
            turret.update();
            telemetry.addData("Target / Current", "%.0f / %.0f", shoot.getTargetVelocity(), velocity);
        }

        switch (state) {
            case WARMUP:
                // 上方仍逐轮更新飞轮、背板、云台和定位，预热时保持闸门关闭。
                telemetry.addData("预热剩余 (s)", "%.1f", Math.max(0, TimeConstants.FLYWHEEL_WARMUP - dt));
                if (dt >= TimeConstants.FLYWHEEL_WARMUP) enter(State.SHOOT_PRE);
                break;
            case SHOOT_PRE:
                if (dt >= TimeConstants.SHOOT_PRE_WAIT) {
                    if (!pathOnly) gate.open();
                    enter(State.SHOOT);
                }
                break;
            case SHOOT:
                if (dt >= TimeConstants.SHOOT_WAIT) {
                    shots++;
                    if (!pathOnly) {
                        gate.close();
                        intake.kick();
                        if (shots == totalShots()) shoot.stop();
                    }
                    enter(State.KICK);
                } else if (!pathOnly && dt >= TimeConstants.SHOOT_FEED_DELAY) {
                    intake.feed();
                }
                break;
            case KICK:
                if (dt >= TimeConstants.KICK_WAIT) {
                    if (!pathOnly) intake.stop();
                    if (shots == totalShots()) {
                        toPark();
                        enter(State.PARK);
                    } else {
                        toPickup(shots);
                        enter(State.TO_PRE);
                    }
                }
                break;
            case TO_PRE:
                if (!follower.isBusy()) {
                    if (!pathOnly) {
                        if (useFlowerTaker) flowerTaker.opentheTaker();
                        intake.intake();
                    }
                    enter(State.PRE);
                }
                break;
            case PRE:
                if (dt >= TimeConstants.INTAKE_PRE_WAIT) {
                    follower.followPath(follower.pathBuilder()
                            .addPath(new BezierLine(pre, taking))
                            .setConstantHeadingInterpolation(pre.getHeading())
                            .build(), INTAKE_POWER, false);
                    enter(State.INTAKING);
                }
                break;
            case INTAKING:
                if (!follower.isBusy()) {
                    rockStep = -1;
                    enter(State.COLLECT);
                    rockIntake(0);
                }
                break;
            case COLLECT:
                if (dt < TimeConstants.INTAKE_WAIT) {
                    rockIntake(dt);
                } else {
                    if (!pathOnly) {
                        if (useFlowerTaker) flowerTaker.closetheTaker();
                        intake.stop();
                    }
                    // 从晃动结束时的实测位姿退回预备点，接原返程曲线。
                    // 从实际停点退回预备点，再由子类补齐通往发射位的后续路径
                    PathBuilder path = follower.pathBuilder()
                            .addPath(new BezierLine(lastPose, pre))
                            .setConstantHeadingInterpolation(pre.getHeading());
                    toShoot(shots, path);
                    enter(State.TO_SHOOT);
                }
                break;
            case TO_SHOOT:
                if (!follower.isBusy()) enter(State.SHOOT_PRE);
                break;
            case PARK:
                if (!follower.isBusy()) enter(State.DONE);
                break;
            case DONE:
                break;
        }

        reportPath();
        telemetry.update();
    }

    /** 按吸取开始后的秒数 seconds 划分往复周期，仅在方向改变时提交新路径。 */
    private void rockIntake(double seconds) {
        // 整数部分是已过周期数，小数部分是本周期进度
        double progress = seconds / (TimeConstants.INTAKE_WAIT / TimeConstants.INTAKE_ROCK_CYCLES);
        int cycle = (int) progress;
        // 每周期先退后进，分界由后退时间占比决定
        boolean back = progress < cycle + TimeConstants.INTAKE_BACK_FRACTION;
        // 偶数表示退，奇数表示进，避免每帧重建同一段路径
        int step = cycle * 2 + (back ? 0 : 1);
        if (step == rockStep) return;
        rockStep = step;

        // 以实测吸取点为基准，每轮退 2 in、进 2.15 in，避免用上一轮的停车误差累加目标。
        // 平分总前移量，逐轮将目标向前推移，单位为英寸
        double advance = ROCK_TOTAL_ADVANCE_IN / TimeConstants.INTAKE_ROCK_CYCLES;
        // 以吸取点为原点的有符号纵向偏移，前进为正
        double offset = back ? cycle * advance - ROCK_BACK_IN : (cycle + 1) * advance;
        // 采用预备点航向（弧度）把车身纵向偏移投影到场地两轴
        double heading = pre.getHeading();
        // 本半周期的场地目标，始终由参考点计算以免累加定位误差
        Pose target = new Pose(taking.getX() + offset * Math.cos(heading),
                taking.getY() + offset * Math.sin(heading), heading);
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierLine(lastPose, target))
                .setConstantHeadingInterpolation(heading)
                .build(), ROCK_POWER, false);
    }

    /** 输出阶段、轮次和场地位姿，允许路径测试增加诊断信息。 */
    protected void reportPath() {
        telemetry.addData("State", "%s   %d/%d", state, shots, totalShots());
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°",
                lastPose.getX(), lastPose.getY(), Math.toDegrees(lastPose.getHeading()));
    }

    /** 返回包括预装球在内的总发射轮数，决定何时转入停车。 */
    protected int totalShots() {
        return 3;
    }

    /** 同时记录预备点 pre、吸取点 taking 和取花器开关，供驶入和退出共用。 */
    protected final void setPickup(Pose pre, Pose taking, boolean useFlowerTaker) {
        this.pre = pre;
        this.taking = taking;
        this.useFlowerTaker = useFlowerTaker;
    }

    /** 根据已完成轮数 shots 选择下一朵花，从当前发射位驶向对应预备点。 */
    protected void toPickup(int shots) {
        if (shots == 1) {
            setPickup(Position.FLOWER_1_PRED, Position.FLOWER_1_INTAKING, true);
            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierLine(Position.SHOOT_1, pre))
                    .setLinearHeadingInterpolation(Position.SHOOT_1.getHeading(), pre.getHeading())
                    .build(), 0.7, true);
        } else {
            setPickup(Position.FLOWER_2_PRED, Position.FLOWER_2_INTAKING, true);
            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierCurve(Position.SHOOT_2, TURN_1, TURN_2, pre))
                    .setHeadingInterpolation(HeadingInterpolator.reversedLinear(
                            Position.SHOOT_2.getHeading(), pre.getHeading()))
                    .build(), TURN_POWER, true);
        }
    }

    /** 在已有退出段 path 后续接返程。第一轮经蜂巢出口，第二轮反向使用绕花控制点。 */
    protected void toShoot(int shots, PathBuilder path) {
        if (shots == 1) {
            path.addPath(new BezierCurve(pre, new Pose(33, 47.17), new Pose(14, 110), Position.HIVE_EXIT))
                    .setLinearHeadingInterpolation(pre.getHeading(), Position.HIVE_EXIT.getHeading())
                    .addParametricCallback(0, () -> follower.setMaxPower(0.75))
                    .addPath(new BezierCurve(Position.HIVE_EXIT, new Pose(52, 110), new Pose(60, 113), Position.SHOOT_2))
                    .setConstantHeadingInterpolation(Position.SHOOT_2.getHeading());
        } else {
            path.addPath(new BezierCurve(pre, TURN_2, TURN_1, Position.SHOOT_2))
                    .setLinearHeadingInterpolation(pre.getHeading(), Position.SHOOT_2.getHeading());
        }
        follower.followPath(path.build(), TURN_POWER, true);
    }

    /** 从第二发射位转向停车点，终点不保持锁定。 */
    protected void toPark() {
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierCurve(Position.SHOOT_2, new Pose(60, 110), new Pose(39, 106.13), Position.PARK))
                .setLinearHeadingInterpolation(Position.SHOOT_2.getHeading(), Position.PARK.getHeading())
                .build(), 0.7, false);
    }

    /** 停止跟随并交接位姿。仅在机构已初始化时停转电机、关闸及恢复舵机。 */
    @Override
    public void stop() {
        follower.breakFollowing();
        Pinpoint.recordAutoPose(lastPose);
        if (pathOnly) return;
        shoot.stop();
        intake.stop();
        gate.close();
        board.restore();
        flowerTaker.closetheTaker();
    }
}
