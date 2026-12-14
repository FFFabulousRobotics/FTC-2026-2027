package org.firstinspires.ftc.teamcode.Auto;

/**
 * 汇总比赛动作的计时参数。时长统一以秒为单位，次数和时间占比单独标注。
 * 手动与自动共用开闸时序，修改总时长也会改变背板补偿可用的时间窗口。
 *
 * <p>先确定计时从哪一刻开始。发射前等、开闸后等、关闸后反转是三段不同的时间。
 * 开闸记为第 0 秒 → SHOOT_FEED_DELAY 开始送球 → SHOOT_WAIT 关闸 → KICK_WAIT 后结束反转。
 * 例如延迟 0.2 秒、总时长 0.7 秒，真正送球和补偿只有 0.5 秒。总时长需要大于延迟。
 *
 * <p>到取球点后，INTAKE_WAIT 除以 INTAKE_ROCK_CYCLES 就是一轮往复的秒数。
 * 周期数要大于零，后退时间占比决定这一轮何时换方向，前进多少则在 NewBeeAuto 里设置。
 * 改完先看遥测的阶段切换，再用实际进球情况核对。时间走完本身无法证明仓内已经有球。
 */
public class TimeConstants {
    // NewBee 系列在 START 后仅为预装球预热一次（秒）。
    public static final double FLYWHEEL_WARMUP = 2.0;

    // 自动到达发射位后固定停留，再开闸（秒）。
    public static final double SHOOT_PRE_WAIT = 0.15;

    // 单位为秒，分别从到达预备点和吸取点开始计时。
    // 到达预备点后留给吸取机构启动的时间
    public static final double INTAKE_PRE_WAIT = 0.1;
    // 进入 COLLECT 后允许底盘往复吸取的总时长
    public static final double INTAKE_WAIT = 5.0;
    // 每轮前 40% 后退，剩余时间前进。
    // 整个吸取窗口内完整的后退和前进周期数
    public static final int INTAKE_ROCK_CYCLES = 5;
    // 每个周期中用于后退的时间比例，剩余部分用于前进
    public static final double INTAKE_BACK_FRACTION = 0.4;

    // 均从开闸开始计时，0.2 秒开始送球，0.7 秒关闸停送。
    // 开闸到启动送球之间的延迟，也是背板补偿起点
    public static final double SHOOT_FEED_DELAY = 0.2;
    // 从开闸到关闸的总时长，已包含送球延迟
    public static final double SHOOT_WAIT = 0.7;
    // 关闸后吸取和传送反转，结束后再离开发射位。
    public static final double KICK_WAIT = 0.3;
}
