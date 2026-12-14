package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;

/**
 * 飞轮速度控制与距离标定表。飞轮与背板共用距离节点，分别读取目标转速和舵机位置。
 * 距离单位为英寸，转速单位为编码器 ticks/s。支持固定档、静止查表和移动预判三种用法。
 *
 * <p>先看表里的 46.91 英寸一行。它同时给出背板 0.895 和飞轮目标 1480 ticks/s。
 * ticks/s 是编码器每秒的计数。驾驶站 Target 是程序请求值，Current 是电机回读，记录标定点时分开看。
 *
 * <p>从一次 update 往下追
 *   distance() 用车身中心到目标的直线距离 → velocity() 决定查表距离 → updateFixed() 写目标并读回转速。
 *   Board 也读这张表，却用实际距离查中间列。打开移动预判后，两列可能取自不同的距离。
 *
 * <p>表内按相邻两行的距离比例插值。比如 32.57 英寸恰在 29.95 和 35.19 中间，
 * 转速取 1420 与 1400 的平均值 1410，板位取 0.790 和 0.850 的平均值 0.820。
 * 新增一行要按距离从小到大插入，避免同距离重复。范围外沿用端点。先用 ShootCurveTest 验证，再联调云台。
 */
@Configurable
public class Shoot {
    // 固定档使用标定时的目标速度，与 46.91 英寸节点一致
    public static final double STATIC_VELOCITY = 1480;

    // 按距离递增排列。每行是一组实测值，背板和飞轮共用同一组距离节点。
    //    距离 (in)   Board   飞轮 (ticks/s)
    // 中间列为归一化板位，末列为目标速度。保留实测局部回落及相邻等值段
    private static final double[][] SHOT_TABLE = {
            {20.21,  0.685,  1380},
            {29.95,  0.790,  1420},
            {35.19,  0.850,  1400},
            {40.54,  0.875,  1440},
            {46.91,  Board.STATIC_POSITION,  STATIC_VELOCITY},
            {50.01,  0.940,  1500},
            {55.19,  0.940,  1500},
            {66.36,  0.935,  1540},
            {87.53,  0.940,  1620}
    };
    // 标定表中背板位置的列下标
    private static final int BOARD_POSITION = 1;
    // 标定表中飞轮目标转速的列下标
    private static final int FLYWHEEL_VELOCITY = 2;

    // 最近一次根据车身中心计算的实际距离，不含预判位移
    public static double distance;
    // 最近下发的速度目标，供遥测与编码器回读对照
    private double targetVelocity;

    // 支持编码器速度控制的飞轮电机
    private DcMotorEx flywheel;

    // 是否用运动预判距离查询速度表
    private boolean MOVING_SHOOT;

    //extend from last year
    // 把场地速度换算成预测位移的时间系数（秒）
    public static double MOVING_SHOOT_LEAD_TIME_SEC = 3.0;
    // 预测位移向量的最大长度（英寸）
    public static double MOVING_SHOOT_MAX_LEAD_IN = 36.0;

    /** 选择移动预判或按当前距离查表，设置在下一次 update 时生效。 */
    public void setShootMode(boolean MOVING_SHOOT) {
        this.MOVING_SHOOT = MOVING_SHOOT;
    }

    /** 绑定飞轮并采用默认的编码器速度模式。 */
    public void init(HardwareMap hardwareMap) {
        flywheel = initFlywheel(hardwareMap);
    }

    /** 返回使用编码器速度控制的电机实例，供正式程序及测试复用。 */
    public static DcMotorEx initFlywheel(HardwareMap hardwareMap) {
        return initFlywheel(hardwareMap, DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /**
     * 按 mode 初始化方向、运行模式及零功率行为。
     * 仅编码器速度模式加载速度 PIDF，返回已配置的电机。
     */
    public static DcMotorEx initFlywheel(HardwareMap hardwareMap, DcMotor.RunMode mode) {
        // 绑定后先启用并清零输出，避免沿用上一程序的指令
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setPower(0.0);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(mode);
        if (mode == DcMotor.RunMode.RUN_USING_ENCODER) {
            flywheel.setVelocityPIDFCoefficients(602.9128, 0, 0, 13.1068);
        }
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return flywheel;
    }

    /**
     * 从 Pinpoint 的最新缓存读取机器人中心，按 Y 选框并缓存、返回直线距离（英寸）。
     */
    public static double distance() {
        // 场地 X、Y 分量都以英寸读取，与目标坐标保持一致
        double x = Pinpoint.pp.getPosX(DistanceUnit.INCH);
        double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);
        // 当前半场对应的固定目标中心
        Pose goal = Position.getShootTarget(y);
        distance = Math.hypot(goal.getX() - x, goal.getY() - y);
        return distance;
    }

    // 分段线性插值，超出实测范围时沿用最近的端点。
    /**
     * 在相邻距离节点间线性插值并返回 column 指定的值。
     * 范围外取端点，非有限距离返回 NaN。
     */
    private static double interpolate(double inches, int column) {
        if (!Double.isFinite(inches)) return Double.NaN;
        if (inches <= SHOT_TABLE[0][0]) return SHOT_TABLE[0][column];
        for (int i = 1; i < SHOT_TABLE.length; i++) {
            // 首个不小于输入距离的节点作为区间上界
            double[] upper = SHOT_TABLE[i];
            if (inches <= upper[0]) {
                // 按距离排序的前一行就是下界
                double[] lower = SHOT_TABLE[i - 1];
                // 输入在本区间内的相对位置，零为下界，一为上界
                double t = (inches - lower[0]) / (upper[0] - lower[0]);
                return lower[column] + t * (upper[column] - lower[column]);
            }
        }
        return SHOT_TABLE[SHOT_TABLE.length - 1][column];
    }

    /** 返回 inches 对应的原始背板位置，微调和计时补偿由 Board 处理。 */
    static double boardPositionAt(double inches) {
        return interpolate(inches, BOARD_POSITION);
    }

    /** 计算本帧目标速度，只有开启预判且平移速度达到阈值时才修正查表距离。 */
    private void velocity() {
        // 局部计算副本，避免预判改变遥测和背板使用的实际距离
        double ShootDistance = distance;

        if(MOVING_SHOOT) {
            // 再读同一定位帧的场地坐标，建立目标方向向量
            double x = Pinpoint.pp.getPosX(DistanceUnit.INCH);
            double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);

            // 预判前按车身所在半场确定目标
            Pose goal = Position.getShootTarget(y);

            // 从机器人中心指向目标的场地分量（英寸）
            double dx = goal.getX() - x;
            double dy = goal.getY() - y;

            // 场地平移速度分量（英寸每秒）
            double vx = Pinpoint.pp.getVelX(DistanceUnit.INCH);
            double vy = Pinpoint.pp.getVelY(DistanceUnit.INCH);

            if(Math.hypot(vx, vy) >= 3.0) {
                // 在预测时段内预计移动的 X、Y 分量
                double leadX = vx * MOVING_SHOOT_LEAD_TIME_SEC;
                double leadY = vy * MOVING_SHOOT_LEAD_TIME_SEC;

                // 按向量总长度限幅，保持移动方向
                double leadLength = Math.hypot(leadX, leadY);
                if(leadLength > MOVING_SHOOT_MAX_LEAD_IN) {
                    // 两轴使用同一比例缩短预测位移
                    double scale = MOVING_SHOOT_MAX_LEAD_IN / leadLength;
                    leadX *= scale;
                    leadY *= scale;
                }

                ShootDistance = Math.hypot(dx - leadX, dy - leadY);
            }

        }

        if (!Double.isFinite(ShootDistance)) {
            targetVelocity = 0;
            return;
        }

        targetVelocity = interpolate(ShootDistance, FLYWHEEL_VELOCITY);
    }

    /** 更新距离和飞轮目标，写入速度并返回实测 ticks/s。 */
    public double update() {
        distance();
        velocity();
        return updateFixed(targetVelocity);
    }

    /** 直接写入 ticksPerSecond 并返回编码器读数，跳过距离计算。 */
    public double updateFixed(double ticksPerSecond) {
        targetVelocity = ticksPerSecond;
        flywheel.setVelocity(targetVelocity);
        return flywheel.getVelocity();
    }

    /** 返回上次请求的速度，单位为 ticks/s。 */
    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** 已绑定电机时先将速度清零，再禁用输出。 */
    public void stop() {
        if (flywheel != null) {
            flywheel.setVelocity(0);
            flywheel.setMotorDisable();
        }
    }
}
