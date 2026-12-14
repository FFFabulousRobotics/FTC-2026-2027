package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;

/**
 * 让底盘依次前后左右移动，使用 Pinpoint 的偏移和转角估计四轮功率偏差，再试用修正系数。
 * 每轮从同一套四轮系数跑完四段，再比较综合误差。结果只在本次运行中生效。
 *
 * <p>先给车身四周留出前后左右移动的空间，保持静止等定位就绪。按 X 开始，按 B 停止。
 * 每次重开都从四轮全 1 开始。跑完前、后、左、右才算一轮，最多比较三轮。
 *
 * <p>一段数据是怎么算出来的？
 *   beginLeg 记起点和朝向 → updateLeg 把场地位移投到车身前向和横向 → 停车后等车稳定。
 *   Trial.record 用偏移和转角估算几种不平衡 → corrected 生成下一组乘数 → score 比较哪组跑得更直。
 *   例如向左走时沿左侧的距离是进度，意外向前或向后的距离才是侧偏。
 *
 * <p>这里测到的是车身运动，四轮偏差是据此推算的。若某方向几乎不动，先看停止原因和实际车轮状态。
 * 最终按 LF、RF、LB、RB 记录最优值。再次实测确认后才考虑更新 Drive，测试不会改动源码。
 */
@TeleOp(name = "Drive Auto Tuner", group = "Tuning")
public class DriveAutoTuner extends OpMode {
    // 前后、横移分别使用的归一化功率
    private static final double FORWARD_POWER = 0.20, STRAFE_POWER = 0.26;
    // 单程目标距离（厘米）和停车后等待时间（秒）
    private static final double DISTANCE_CM = 35, SETTLE_S = 0.4;
    // 将弧度误差折算成厘米代价的权重
    private static final double TURN_WEIGHT_CM = 30;
    // 依次执行的四个运动方向
    private static final String[] DIRECTIONS = {"前", "后", "左", "右"};
    // 按前进和向右为正指定各段符号
    private static final int[] SIGN = {1, -1, -1, 1}; // Drive 正方向为前、右
    // 等待、移动、停车稳定、完成和中止五个阶段
    private enum State { IDLE, MOVE, SETTLE, DONE, STOPPED }

    // 应用当前候选四轮系数的底盘实例
    private final Drive drive = new Drive();
    // 提供场地位置和航向
    private final Pinpoint pinpoint = new Pinpoint();
    // 移动段开始、停车稳定开始时分别清零
    private final ElapsedTime timer = new ElapsedTime();
    // 当前测试阶段，决定是否继续采样
    private State state = State.IDLE;
    // 当前轮、全 1 基线及误差最小的一轮
    private Trial current, baseline, best;
    // 当前轮次、方向下标和最优轮号
    private int round, leg, bestRound;
    // 按轮次拼接的综合误差记录
    private String scores;
    // 当前位姿、整轮测试原点和本段起始位姿，距离为厘米、角度为弧度
    private double x, y, heading, originX, originY, startX, startY, startHeading;
    // 主方向进度、侧偏、转角和最近有效进度对应的时间记录，时间单位为秒
    private double along, cross, turn, lastProgress, lastTime, moveTime;
    // 驾驶站提示或停止原因
    private String status = "空出四周各 1 米，保持静止，等待 Pinpoint 就绪";

    /** 绑定底盘与定位设备，启动静止航向校准。 */
    @Override public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        Pinpoint.pp.recalibrateIMU();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    /** 等待定位就绪后提示开始方法。 */
    @Override public void init_loop() {
        if (readPose()) status = "START 后按 X 开始，B 停止";
        show();
    }

    /** 更新本帧厘米坐标和弧度航向，返回读数是否可参与计算。 */
    private boolean readPose() {
        pinpoint.update();
        x = Pinpoint.pp.getPosX(DistanceUnit.CM);
        y = Pinpoint.pp.getPosY(DistanceUnit.CM);
        heading = Pinpoint.pp.getHeading(AngleUnit.RADIANS);
        return Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
    }

    /** X 启动全 1 基线，B 中止。运动中只在读数有效时推进测量。 */
    @Override public void loop() {
        // 本帧新的开始请求，避免按住 X 连续重开
        boolean start = gamepad1.xWasPressed();
        if (gamepad1.b) {
            abort("B 已停止");
        } else if (state == State.MOVE || state == State.SETTLE) {
            if (!readPose()) abort("Pinpoint 异常");
            else updateLeg();
        } else if ((start || state == State.IDLE) && !readPose()) {
            status = "等待 Pinpoint 就绪，静止后按 X";
        } else if (start) {
            originX = x;
            originY = y;
            round = 1;
            scores = "";
            baseline = best = null;
            beginTrial(new Trial(1, 1, 1, 1));
        } else if (state == State.IDLE) {
            status = "X 开始，B 停止";
        }
        show();
    }

    /** 应用 trial 的四轮系数，从第一段前进开始测试。 */
    private void beginTrial(Trial trial) {
        current = trial;
        drive.setFactors(trial.lf, trial.rf, trial.lb, trial.rb);
        leg = 0;
        beginLeg();
    }

    /** 保存本段起始位姿，清除进度并按方向下发功率。 */
    private void beginLeg() {
        startX = x;
        startY = y;
        startHeading = heading;
        along = cross = turn = lastProgress = lastTime = moveTime = 0;
        timer.reset();
        state = State.MOVE;
        status = round == 1 ? "基准测试" : "修正复测";
        if (leg < 2) drive.update(SIGN[leg], 0, 0, FORWARD_POWER);
        else drive.update(0, SIGN[leg], 0, STRAFE_POWER);
    }

    /** 把场地位移投影到出发时的车身坐标，检查进度和偏移，停车稳定后计入本轮。 */
    private void updateLeg() {
        // 相对本段起点的场地位移（厘米）
        double dx = x - startX, dy = y - startY;
        // 沿起始车头朝向的有符号距离
        double forward = dx * Math.cos(startHeading) + dy * Math.sin(startHeading);
        // 向车身右侧为正的横移量
        double right = dx * Math.sin(startHeading) - dy * Math.cos(startHeading);
        along = SIGN[leg] * (leg < 2 ? forward : right);
        cross = leg < 2 ? right : forward;
        turn = AngleUnit.normalizeRadians(startHeading - heading); // 顺时针为正
        // 在移动或稳定阶段内已经过的秒数
        double t = timer.seconds();
        if (state == State.MOVE) moveTime = t;

        if (Math.hypot(x - originX, y - originY) > 55 || along < -2 || along > 45
                || Math.abs(cross) > 9 || Math.abs(turn) > Math.toRadians(15)) {
            abort("偏移过大，请检查方向、定位和场地");
            return;
        }
        if (state == State.MOVE) {
            if (along >= DISTANCE_CM) {
                drive.stop();
                state = State.SETTLE;
                timer.reset();
            } else if (t >= 4) {
                abort("4 秒内未走完 35 cm");
            } else if (along >= lastProgress + 1) {
                lastProgress = along;
                lastTime = t;
            } else if (t - lastTime >= 0.7) {
                abort("连续 0.7 秒进度不足 1 cm");
            }
        } else if (t >= SETTLE_S) {
            if (along < DISTANCE_CM - 3) {
                abort("停车回退过大");
                return;
            }
            current.record(leg, along, cross, turn);
            if (++leg < 4) beginLeg();
            else finishTrial();
        }
    }

    /** 比较各轮分数，选择保留当前最佳值或降低修正幅度再测试。 */
    private void finishTrial() {
        scores += String.format("%.2f  ", current.score());
        if (baseline == null) baseline = current;
        if (best == null || current.score() < best.score()) {
            best = current;
            bestRound = round;
        }
        if (round == 3 || (round > 1 && best.score() < 0.5)) {
            drive.setFactors(best.lf, best.rf, best.lb, best.rb);
            state = State.DONE;
            status = best == baseline ? "未改善，保留全 1" : "复测完成，仅本次有效";
            return;
        }
        round++;
        beginTrial(best.corrected(best == current ? 0.65 : 0.325));
    }

    /** 停车并保留 reason 供驾驶站查看。 */
    private void abort(String reason) {
        drive.stop();
        state = State.STOPPED;
        status = reason + "，X 从全 1 重测";
    }

    /** 退出时无条件停止底盘。 */
    @Override public void stop() {
        drive.stop();
    }

    /** 显示方向、行程、基线估计与最优系数，便于人工复核。 */
    private void show() {
        telemetry.addLine(status);
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        if (state == State.MOVE || state == State.SETTLE
                || (state == State.STOPPED && round > 0 && leg < DIRECTIONS.length)) {
            telemetry.addData("轮次 / 方向", "%d/3  %s  %s", round, DIRECTIONS[leg], state);
            telemetry.addData("功率 / 移动用时", "%.2f / %.2f s", leg < 2 ? FORWARD_POWER : STRAFE_POWER, moveTime);
            telemetry.addData("行程 / 偏移 / 转角", "%.1f cm / %+.1f cm / %+.1f°",
                    along, cross, Math.toDegrees(turn));
        }
        if (best != null) {
            telemetry.addData("各轮综合误差 (cm)", "%s 最优第 %d 轮", scores, bestRound);
            telemetry.addData("基准估计偏差 LF/RF/LB/RB", "%+.1f%% / %+.1f%% / %+.1f%% / %+.1f%%",
                    100 * baseline.lfError(), 100 * baseline.rfError(),
                    100 * baseline.lbError(), 100 * baseline.rbError());
            telemetry.addData("最优 LF / RF / LB / RB", "%.4f / %.4f / %.4f / %.4f",
                    best.lf, best.rf, best.lb, best.rb);
            telemetry.addData("最优 偏移 RMS / 转角 RMS", "%.2f cm / %.2f°",
                    Math.sqrt(best.crossSq / 4), Math.toDegrees(Math.sqrt(best.turnSq / 4)));
        }
        telemetry.update();
    }

    /**
     * Pinpoint 只能估计四轮的相对差异。反向行程统一符号后，分离对角、左右和前后差。
     * 封装一轮的四个轮系数和四段运动累计量，统一进行评分和下一轮估计。
     */
    static class Trial {
        // 按左前、右前、左后、右后排列的功率乘数
        final double lf, rf, lb, rb;
        // 对角、左右、前后偏差分量及侧偏、转角平方和
        double diagonal, side, axle, crossSq, turnSq;

        /** 固定本轮测试系数，四段运动期间共用。 */
        Trial(double lf, double rf, double lb, double rb) {
            this.lf = lf;
            this.rf = rf;
            this.lb = lb;
            this.rb = rb;
        }

        /** 把第 leg 段的纵向进度、侧偏和转角累计为可比较的误差分量。 */
        void record(int leg, double along, double cross, double turn) {
            crossSq += cross * cross;
            turnSq += turn * turn;
            // 用中间航向消除转动引起的弧线偏移，再估计麦轮串轴误差。
            // 用半转角近似运动期间的平均航向变化
            double half = (leg < 2 ? turn : -turn) / 2;
            // 扣除车身旋转造成的部分侧移，统一正反方向符号
            double drift = SIGN[leg] * cross * Math.cos(half) - along * Math.sin(half);
            diagonal += drift / along / 4;
            // 把转角折算成相对行程误差
            double yaw = SIGN[leg] * turn * TURN_WEIGHT_CM / along;
            if (leg < 2) side += yaw / 2;
            else axle += yaw / 2;
        }

        /** 返回四段侧偏与加权转角的均方根综合值，越小越好。 */
        double score() {
            return Math.sqrt((crossSq + TURN_WEIGHT_CM * TURN_WEIGHT_CM * turnSq) / 4);
        }

        /** 按左前轮符号合成三项偏差。 */
        double lfError() { return diagonal + side + axle; }
        /** 按右前轮符号合成三项偏差。 */
        double rfError() { return -diagonal - side + axle; }
        /** 按左后轮符号合成三项偏差。 */
        double lbError() { return -diagonal + side - axle; }
        /** 按右后轮符号合成三项偏差。 */
        double rbError() { return diagonal - side - axle; }

        /** 用增益 gain 缩放误差后生成新一轮，保留原始测试数据。 */
        Trial corrected(double gain) {
            return new Trial(trim(lf, gain * lfError()), trim(rf, gain * rfError()),
                    trim(lb, gain * lbError()), trim(rb, gain * rbError()));
        }

        /** 从旧系数减去本次修正量，并限制在允许的试验区间。 */
        private static double trim(double factor, double error) {
            return Range.clip(factor - error, 0.88, 1.12);
        }
    }
}
