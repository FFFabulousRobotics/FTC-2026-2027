package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;

/**
 * 根据 Pinpoint 位姿计算云台方向，处理旋转中心偏移、车身转动、角度跨界及双舵机同步。
 * 每次更新返回目标与指令之间的差异。代码没有独立的云台角度传感器，指令角不能当作实测角。
 *
 * <p>想知道车转动时云台为什么也转，先画两支箭头。一支指向车头，另一支从云台转轴指向目标。
 * 两支箭头之间的夹角就是云台相对车身应转的角度。比如车头方向 20 度、目标方向 50 度，忽略补偿时云台应转 30 度。
 *
 * <p>沿着 calculateAim() 读
 *   1. 车身中心按朝向后移到云台转轴。转轴和车身中心不同，所以这里的 distance 可能与 Shoot 不相同。
 *   2. atan2 算场地方位，减去车头航向，加手调偏移和角速度补偿，得到期望角。
 *   3. 检查可用行程，处理跨越正负 180 度的情况，再平滑并限制这一帧最多能走多少。
 *   4. commandTurretAngle() 把角度换成公共位置，左加右减预紧量，分别写两只舵机。
 *
 * <p>排查偏差先看 hasTarget，再核对车的位置、航向和所选目标。aimErrorDeg 接近零仅说明指令跟上了目标。
 * 舵机有没有真的走到那里，要对照机械零位。可依次看 TurretZeroTest、TurretLimitTest 和 TurretTest。
 */
@Configurable
public class Turret {
    // 去年云台的初始参数；今年需实测传动比、舵机行程、零位、预紧和轴心偏移。
    // 云台转角到舵机转角的传动比
    public static double TURRET_GEAR_RATIO = 0.89;
    // 舵机归一化全行程对应的角度（度）
    public static double TURRET_SERVO_RANGE_DEG = 353;
    // 两侧共同的中心位置修正，单位为舵机行程比例
    public static double TURRET_SERVO_OFFSET = 0.0;
    /**
     * 左加右减的预紧量，保持两路指令的平均值不变。
     * Paired-servo preload: added to t1 and subtracted from t2.
     */
    public static double TURRET_SERVO_INTERLOCK_OFFSET = 0.0035;
    /**
     * 转轴相对车身中心的纵向后移量，单位为英寸。
     * Robot-center to turret-center distance; positive means behind the robot.
     */
    public static double TURRET_REAR_OFFSET_IN = 1.77;
    // 机械旋转方向与角度正方向之间的符号
    public static double TURRET_ANGLE_SIGN = 1.0;
    // Turret Limit Test：右限 0.4375，左限 0.9538（双舵机基准位置）。
    // 允许的最小车身相对角（度）
    public static double TURRET_MIN_SAFE_ANGLE = -24.79;
    // 允许的最大车身相对角（度）
    public static double TURRET_MAX_SAFE_ANGLE = 180.0;

    // Aiming behavior.
    // 车身角速度补偿的无量纲倍率
    public static double OMEGA_FEEDFORWARD_GAIN = 1.0;
    /**
     * 用于估计转动期间方向变化的响应时间（秒）。
     * Friend-code angular-velocity compensation time.
     */
    public static double SERVO_RESPONSE_LATENCY = 0.1;
    // 角速度低通滤波中新采样所占的权重
    public static double OMEGA_FILTER_ALPHA = 0.7;
    /**
     * 角度一阶平滑时间常数（秒），非正时跳过平滑。
     * Smoothing time constant (s); ~0.04 = smooth but quick at 50 Hz.
     */
    public static double SERVO_FILTER_TAU_S = 0.04;
    /**
     * 每秒允许的最大指令角变化（度）。
     * Prevents a wrap crossing from commanding almost the full servo travel at once.
     */
    public static double TURRET_MAX_SLEW_RATE_DEG_PER_SEC = 540.0;
    /**
     * 跨越行程端点时保持边界的迟滞宽度（度）。
     * Hold the nearest endpoint for small unreachable crossings past +/-180 degrees.
     */
    public static double TURRET_WRAP_HOLD_HYSTERESIS_DEG = 15.0;
    /**
     * 限制单次更新采用的最大时间间隔（秒）。
     * Caps the time used by the slew limiter after a delayed robot loop.
     */
    public static double TURRET_CONTROL_MAX_DT_S = 0.05;

    // 舵机位置取整步长，减少微小重复指令
    private static final double SERVO_POSITION_QUANTUM = 0.0005;

    /**
     * 单次计算的快照。读取目标角和误差前先检查 hasTarget。
     * What the aim loop produced this iteration — feed telemetry with it.
     */
    public static class AimResult {
        // 本帧通过定位、几何和指令范围检查时为真
        public boolean hasTarget;
        // 从云台旋转中心量到目标的距离（英寸）
        public double distance;
        // 已计入手调和车身角速度的期望相对角（度）
        public double targetTurretAngleDeg;
        // 平滑和限速后的云台指令角（度）
        public double turretAngleDeg;
        // 期望角减指令角后归一化的差值（度）
        public double aimErrorDeg;
        // 最邻近的等效角落在允许行程之外时为真
        public boolean wrapProtected;
    }

    // 左右舵机共享基准位置，分别施加相反的预紧偏移
    private Servo leftturret, rightturret;
    // 由外层循环刷新的定位设备
    private GoBildaPinpointDriver pp;
    // 操作手累计的相对角修正（度）
    private double yawOffsetDeg;
    // 滤波后的车身角速度（度每秒）
    private double filteredOmega;
    // 首个有效采样直接作为滤波初值
    private boolean omegaFilterInitialized;
    // 上一次发出的平滑角度，也是下一步限速的起点
    private double filteredTargetAngle;
    // 上次更新的单调时钟时间戳（纳秒）
    private long lastUpdateNanos;
    // 量化并限制行程后的公共位置
    private double lastServoPosition = 0.5;
    // 最近计算的左侧预紧指令
    private double lastServo1Position = 0.5;
    // 最近计算的右侧预紧指令
    private double lastServo2Position = 0.5;
    // 左舵机最近写入值，用于跳过重复写操作
    private double lastWrittenServo1Position = Double.NaN;
    // 右舵机最近写入值，初始为 NaN 以确保首次写入
    private double lastWrittenServo2Position = Double.NaN;

    /** 重置手调与角速度滤波，从舵机已有指令估计初始角，再连接定位设备。 */
    public void init(HardwareMap hardwareMap) {
        yawOffsetDeg = 0;
        omegaFilterInitialized = false;
        // 以前一程序的指令估计初态，减少模式切换时的位置突变
        double previousAngle = initServos(hardwareMap);
        pp = hardwareMap.get(GoBildaPinpointDriver.class, "pp");
        filteredTargetAngle = previousAngle;
        lastUpdateNanos = System.nanoTime();
        commandTurretAngle(filteredTargetAngle);
    }

    /**
     * 绑定左右舵机并反算初始角度（度），估计值不在允许范围时返回零。
     * 只绑定云台，返回上次指令估算的角度，不移动舵机。
     */
    public double initServos(HardwareMap hardwareMap) {
        leftturret = hardwareMap.get(Servo.class, "leftturret");
        rightturret = hardwareMap.get(Servo.class, "rightturret");
        leftturret.setDirection(Servo.Direction.FORWARD);
        rightturret.setDirection(Servo.Direction.FORWARD);
        lastWrittenServo1Position = lastWrittenServo2Position = Double.NaN;
        // 两路求均值抵消方向相反的预紧偏移
        double previousBase = (leftturret.getPosition() + rightturret.getPosition()) * 0.5;
        // 去掉中心偏置后按传动比反算云台角
        double previousAngle = (previousBase - 0.5 - TURRET_SERVO_OFFSET)
                * TURRET_SERVO_RANGE_DEG / (TURRET_ANGLE_SIGN * TURRET_GEAR_RATIO);
        return isAngleSafe(previousAngle) ? previousAngle : 0;
    }

    /** 读取已刷新的定位，自动选择当前半场目标并返回本帧结果。 */
    public AimResult update() {
        return update(null);
    }

    /** addsub 为真时微调增加一度，否则减少一度，累计值按整圈归一化。 */
    public void feedforward(boolean addsub) {
        yawOffsetDeg = normalizeDeg(yawOffsetDeg + (addsub ? 1 : -1));
    }

    /** 清除操作手叠加的角度偏移。 */
    public void resetFeed() {
        yawOffsetDeg = 0;
    }

    /** 返回当前手动微调量（度）。 */
    public double getFeed() {
        return yawOffsetDeg;
    }

    /**
     * goal 为空时按 Y 选框。定位尚未就绪时保留指令并返回无有效目标的结果。
     * 自动需要指定目标时，仅传入目标坐标。
     */
    public AimResult update(Pose goal) {
        // 为未就绪分支保存当前指令角
        AimResult result = new AimResult();
        result.turretAngleDeg = filteredTargetAngle;
        if (pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            omegaFilterInitialized = false;
            lastUpdateNanos = System.nanoTime();
            return result;
        }
        // 机器人中心的场地坐标（英寸）
        double x = pp.getPosX(DistanceUnit.INCH), y = pp.getPosY(DistanceUnit.INCH);
        if (goal == null) goal = Position.getShootTarget(y);
        return calculateAim(x, y, pp.getHeading(AngleUnit.DEGREES),
                pp.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES),
                goal.getX(), goal.getY());
    }

    /**
     * 根据车身和目标的英寸坐标、航向角及角速度计算本帧命令。
     * 角度用度，角速度用度每秒。
     * 返回目标有效性与指令误差。
     */
    private AimResult calculateAim(double robotX, double robotY, double headingDeg,
                            double omegaDegPerSec, double targetX, double targetY) {
        // 本次调用的独立遥测结果，校验失败时保留无效标志
        AimResult result = new AimResult();
        // 两次计算之间实际经过的秒数
        double dt = calculateDtSeconds();
        // 用于平滑和限速的时间步长，异常长帧受上限约束
        double controlDt = dt > 0
                ? Math.min(dt, Math.max(0.001, TURRET_CONTROL_MAX_DT_S))
                : 0.02;

        // Pinpoint reports the robot center. Rotate the rearward robot-frame
        // offset into field coordinates to aim from the actual turret pivot.
        // 从车身中心沿航向后移，得到转轴的场地 X 和 Y
        double turretX = turretX(robotX, headingDeg);
        double turretY = turretY(robotY, headingDeg);

        // 从转轴指向目标的向量，决定距离和绝对方位
        double targetVectorX = targetX - turretX;
        double targetVectorY = targetY - turretY;
        result.distance = Math.hypot(targetVectorX, targetVectorY);
        if (!Double.isFinite(result.distance) || result.distance < 0.1
                || !Double.isFinite(headingDeg) || !Double.isFinite(omegaDegPerSec)) {
            center();
            return result;
        }

        if (!omegaFilterInitialized) {
            filteredOmega = omegaDegPerSec;
            omegaFilterInitialized = true;
        } else {
            filteredOmega += OMEGA_FILTER_ALPHA * (omegaDegPerSec - filteredOmega);
        }

        // atan2 给出场地系方位，转换成度后再与航向相减
        double absoluteYaw = Math.toDegrees(
                Math.atan2(targetVectorY, targetVectorX));
        // 车身系目标角，包含操作手的零点修正
        double relativeAngle = normalizeDeg(
                absoluteYaw - normalizeDeg(headingDeg) + yawOffsetDeg);
        // Lead the servo by the robot's rotation over its response latency.
        // 车身转动期间云台相对指令需向相反方向变化
        double feedforward = -OMEGA_FEEDFORWARD_GAIN * filteredOmega * SERVO_RESPONSE_LATENCY;
        // 归一化后再判断机械行程是否允许
        double targetAngle = normalizeDeg(relativeAngle + feedforward);
        result.targetTurretAngleDeg = targetAngle;

        if (!isAngleSafe(targetAngle)) {
            center();
            return result;
        }

        // 与上一指令角差最小的整圈等效角，可能超出实际行程
        double nearestEquivalent = filteredTargetAngle
                + normalizeDeg(targetAngle - filteredTargetAngle);
        result.wrapProtected = nearestEquivalent < TURRET_MIN_SAFE_ANGLE
                || nearestEquivalent > TURRET_MAX_SAFE_ANGLE;
        // 根据端点迟滞策略选出的本轮可用方向
        double servoReachableTarget = chooseServoReachableTarget(
                targetAngle, nearestEquivalent);

        // 由时间常数和实际控制周期求本帧跟随比例
        double alpha = SERVO_FILTER_TAU_S > 0
                ? 1.0 - Math.exp(-controlDt / SERVO_FILTER_TAU_S) : 1.0;
        // 一阶平滑给出的候选角位移（度）
        double filteredStep = (servoReachableTarget - filteredTargetAngle) * alpha;
        // 本帧允许的最大角位移（度）
        double maxStep = Math.max(0.0, TURRET_MAX_SLEW_RATE_DEG_PER_SEC) * controlDt;
        filteredTargetAngle = Range.clip(
                filteredTargetAngle + Range.clip(filteredStep, -maxStep, maxStep),
                TURRET_MIN_SAFE_ANGLE, TURRET_MAX_SAFE_ANGLE);

        result.hasTarget = true;
        result.turretAngleDeg = filteredTargetAngle;
        result.aimErrorDeg = normalizeDeg(targetAngle - filteredTargetAngle);
        commandTurretAngle(filteredTargetAngle);
        return result;
    }

    /** 清零滤波角并同步时钟，向舵机发送中心指令。 */
    private void center() {
        filteredTargetAngle = 0;
        lastUpdateNanos = System.nanoTime();
        commandTurretAngle(0);
    }

    /** 返回未叠加左右预紧的公共位置。 */
    public double getLastServoPosition() {
        return lastServoPosition;
    }

    /** 返回最近的左舵机指令位置。 */
    public double getLastServo1Position() {
        return lastServo1Position;
    }

    /** 返回最近的右舵机指令位置。 */
    public double getLastServo2Position() {
        return lastServo2Position;
    }

    /**
     * 按 angleDeg（度）直接下发双舵机指令。
     * 超出范围时返回假，合法且无需重写时也返回真。
     */
    public boolean commandTurretAngle(double angleDeg) {
        if (!isAngleSafe(angleDeg)) return false;
        // 将角度端点换算为两个舵机基准位置，用较小和较大值兼容反向安装
        double a = servoPosition(TURRET_MIN_SAFE_ANGLE);
        double b = servoPosition(TURRET_MAX_SAFE_ANGLE);
        // 先取整再限位，避免左限 0.9538 被向外取整到 0.9540。
        lastServoPosition = Range.clip(quantize(servoPosition(angleDeg)), Math.min(a, b), Math.max(a, b));
        lastServo1Position = lastServoPosition + TURRET_SERVO_INTERLOCK_OFFSET;
        lastServo2Position = lastServoPosition - TURRET_SERVO_INTERLOCK_OFFSET;

        if (lastServo1Position != lastWrittenServo1Position) {
            leftturret.setPosition(lastServo1Position);
            lastWrittenServo1Position = lastServo1Position;
        }
        if (lastServo2Position != lastWrittenServo2Position) {
            rightturret.setPosition(lastServo2Position);
            lastWrittenServo2Position = lastServo2Position;
        }
        return true;
    }

    /** 将相对角（度）映射为含中心修正的基准位置，尚未叠加两侧预紧。 */
    private static double servoPosition(double angleDeg) {
        return 0.5
                + TURRET_ANGLE_SIGN * angleDeg * TURRET_GEAR_RATIO / TURRET_SERVO_RANGE_DEG
                + TURRET_SERVO_OFFSET;
    }

    /** 检查角度是否有限、在机械范围内，并确认预紧后两路位置均留有余量。 */
    private static boolean isAngleSafe(double angleDeg) {
        // 先计算公共基准，再分别检查左右实际指令范围
        double basePosition = servoPosition(angleDeg);
        double servo1Position = basePosition + TURRET_SERVO_INTERLOCK_OFFSET;
        double servo2Position = basePosition - TURRET_SERVO_INTERLOCK_OFFSET;
        return Double.isFinite(angleDeg)
                && angleDeg >= TURRET_MIN_SAFE_ANGLE
                && angleDeg <= TURRET_MAX_SAFE_ANGLE
                && servo1Position >= 0.01
                && servo1Position <= 0.99
                && servo2Position >= 0.01
                && servo2Position <= 0.99;
    }

    /** 将位置舍入到最近的离散步长。 */
    private static double quantize(double position) {
        return Math.round(position / SERVO_POSITION_QUANTUM) * SERVO_POSITION_QUANTUM;
    }

    /**
     * 等效角略微越界时保持端点，超过迟滞宽度后返回归一化目标角。
     *
     * Selects a physical servo target for a circular angle. Small crossings
     * just beyond a mechanical endpoint hold that endpoint. Once the target is
     * farther past the endpoint than the hysteresis, the turret takes the long
     * but reachable path through its range; the slew limiter controls that move.
     */
    private static double chooseServoReachableTarget(double wrappedTarget,
                                                     double nearestEquivalent) {
        // 迟滞宽度以度计，负值按零处理
        double hysteresis = Math.max(0.0, TURRET_WRAP_HOLD_HYSTERESIS_DEG);
        if (nearestEquivalent > TURRET_MAX_SAFE_ANGLE) {
            if (nearestEquivalent - TURRET_MAX_SAFE_ANGLE <= hysteresis) {
                return TURRET_MAX_SAFE_ANGLE;
            }
            return wrappedTarget;
        }
        if (nearestEquivalent < TURRET_MIN_SAFE_ANGLE) {
            if (TURRET_MIN_SAFE_ANGLE - nearestEquivalent <= hysteresis) {
                return TURRET_MIN_SAFE_ANGLE;
            }
            return wrappedTarget;
        }
        return nearestEquivalent;
    }

    /** 返回转轴在场地 X 轴的位置（英寸），航向输入为度。 */
    private static double turretX(double robotX, double headingDeg) {
        return robotX - TURRET_REAR_OFFSET_IN * Math.cos(Math.toRadians(headingDeg));
    }

    /** 返回转轴在场地 Y 轴的位置（英寸），航向输入为度。 */
    private static double turretY(double robotY, double headingDeg) {
        return robotY - TURRET_REAR_OFFSET_IN * Math.sin(Math.toRadians(headingDeg));
    }

    /** 更新单调时钟并返回经过的秒数，无前一采样时返回零。 */
    private double calculateDtSeconds() {
        // 纳秒时间戳只用于计算间隔，不代表墙钟时间
        long now = System.nanoTime();
        double dt = lastUpdateNanos == 0L ? 0.0 : (now - lastUpdateNanos) / 1e9;
        lastUpdateNanos = now;
        return dt;
    }

    /** 把有限角度折回负 180 至正 180 度，保留端点符号，非有限值原样返回。 */
    private static double normalizeDeg(double angleDeg) {
        if (!Double.isFinite(angleDeg)) {
            return angleDeg;
        }
        angleDeg %= 360.0;
        if (angleDeg > 180.0) angleDeg -= 360.0;
        if (angleDeg < -180.0) angleDeg += 360.0;
        return angleDeg;
    }
}
