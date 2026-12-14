package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Auto.TimeConstants;

/**
 * 管理背板舵机。先确定距离曲线或固定档的基准位置，再按开闸计时临时降低板位。
 * 将持续生效的手动微调与单次发射补偿分开。所有位置均使用舵机归一化指令值。
 *
 * <p>第一次看舵机代码，先记住 setPosition 收到的是行程比例。0.895 表示一个位置指令，不能读成 89.5 度。
 * 要看球为什么飞高或飞低，先分清是哪一步改了板位。
 *
 * <p>曲线模式的顺序
 *   Shoot.distance() 量车到目标的距离 → boardPositionAt() 在标定表里查位置。
 *   加上操作手的 feed 微调 → clipPosition() 限制行程 → 存成 basePosition。
 *   开闸等待结束后逐渐向 end 移动 → 关闸时恢复 basePosition。
 *
 * <p>固定档改 STATIC_POSITION，距离曲线改 Shoot.SHOT_TABLE。两处共用 46.91 英寸的值。
 * 例如固定档从 0.895 开始，打开补偿后按 0.130 的行程向 0.765 移动。近端则受下限约束。
 * 只检查机械行程用 BoardTest，想观察开闸过程中板位如何变化用 BoardCompensationTuner。
 */
public class Board {
    // 硬件映射中名为 board 的位置舵机
    private Servo board;

    // 默认初始化位置，同时作为允许的最大指令
    public static final double BOARD_INIT_POSITION = 0.94;
    // 机械行程下限，补偿终点也受此值限制
    public static final double BOARD_MIN_POSITION = 0.57;
    // Static 固定档及 46.91 英寸标定点共用的基准
    public static final double STATIC_POSITION = 0.895;
    // 沿用原补偿测试的下降量，独立于 Static 固定板位。
    // 计算补偿行程所用的历史起点
    public static final double COMPENSATION_START_POSITION = 0.930;
    // 实测补偿终点，同时作为调参器的初始值
    public static final double COMPENSATION_END_POSITION = 0.800;
    // 单次送球期间最多降低的板位差值
    private static final double SHOT_DROP = COMPENSATION_START_POSITION - COMPENSATION_END_POSITION;
    // 初始化时保存的固定档位置，切换曲线不覆盖它
    private double fixedPosition;
    // 本帧未施加计时补偿的板位，关闸时恢复到这里
    private double basePosition;
    // 叠加在距离曲线上的有符号微调量
    private double feed = 0.0;

    /** 从 hardwareMap 绑定舵机并采用默认板位。 */
    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, BOARD_INIT_POSITION);
    }

    /** 限制 initialPosition 到机械行程内，保存固定档并清除之前的微调。 */
    public void init(HardwareMap hardwareMap, double initialPosition) {
        board = hardwareMap.get(Servo.class, "board");
        fixedPosition = clipPosition(initialPosition);
        basePosition = fixedPosition;
        restore();
        feed = 0.0;
    }

    /** 将 position 限制到允许区间，非有限输入回到初始化位置。 */
    public static double clipPosition(double position) {
        return Double.isFinite(position) ? Range.clip(position, BOARD_MIN_POSITION, BOARD_INIT_POSITION)
                : BOARD_INIT_POSITION;
    }

    /** 按当前距离刷新板位，不叠加发射过程中的下降量。 */
    public void update() {
        update(0.0);
    }

    /** 用实时距离和微调量确定基准，shotSeconds 为开闸后的秒数，空闲时传零。 */
    public void update(double shotSeconds) {
        // 机器人中心到当前目标的距离，单位为英寸
        double distance = Shoot.distance();
        basePosition = clipPosition(Shoot.boardPositionAt(distance) + feed);
        // 近端直接取机械下限，其他距离按实测行程计算终点
        double end = distance <= 20.0 ? BOARD_MIN_POSITION : basePosition - SHOT_DROP;
        updateCompensation(shotSeconds, TimeConstants.SHOOT_WAIT, end);
    }

    /**
     * Static 沿用初始化时的板位，不跟随定位距离。
     * 重新取出初始化时的固定板位，仅按 shotSeconds 施加本次补偿。
     */
    public void updateFixed(double shotSeconds) {
        basePosition = fixedPosition;
        updateCompensation(shotSeconds, TimeConstants.SHOOT_WAIT, basePosition - SHOT_DROP);
    }

    // 与闸门共用计时。先限制终点再插值，近距离也用完整的送球时间。
    /**
     * shotSeconds 与 shootWait 都从开闸算起，单位为秒。
     * 送球期间向 endPosition 线性移动，窗口外恢复基准。
     */
    public void updateCompensation(double shotSeconds, double shootWait, double endPosition) {
        // 闸门打开后等待传送启动的秒数
        double delay = TimeConstants.SHOOT_FEED_DELAY;
        if (shotSeconds > delay && shotSeconds < shootWait) {
            // 终点既要满足行程限制，也不能高于本次起点
            double end = Math.min(basePosition, clipPosition(endPosition));
            // 扣除等待时间后的送球进度，从零变化到一
            double progress = (shotSeconds - delay) / (shootWait - delay);
            board.setPosition(basePosition + (end - basePosition) * progress);
        } else {
            restore();
        }
    }

    /** 只恢复当前基准指令，保留曲线微调量。 */
    public void restore() {
        board.setPosition(basePosition);
    }

    /** addsub 为真时增加一档，否则减一档，累计量不超过全行程。 */
    public void feedforward(boolean addsub) {
        feed += addsub ? 0.02 : -0.02;
        // 允许累计微调的最大绝对值
        double travel = BOARD_INIT_POSITION - BOARD_MIN_POSITION;
        feed = Range.clip(feed, -travel, travel);
    }

    /** 清除累计板位偏移，下次刷新使用原曲线。 */
    public void resetFeed() {
        feed = 0.0;
    }

    /** 返回曲线基准上的微调量，不含开闸补偿。 */
    public double getFeed() {
        return feed;
    }

    /** 返回舵机最近的位置指令，不能据此判断机构是否已到位。 */
    public double getPosition() {
        return board.getPosition();
    }
}
