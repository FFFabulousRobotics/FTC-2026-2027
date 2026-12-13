package org.firstinspires.ftc.teamcode.Auto;

public class TimeConstants {
    // NewBee 系列在 START 后仅为预装球预热一次（秒）。
    public static final double FLYWHEEL_WARMUP = 2.0;

    // 自动到达发射位后固定停留，再开闸（秒）。
    public static final double SHOOT_PRE_WAIT = 0.15;

    // 单位为秒，分别从到达预备点和吸取点开始计时。
    public static final double INTAKE_PRE_WAIT = 0.1;
    public static final double INTAKE_WAIT = 5.0;
    // 每轮前 40% 后退，剩余时间前进。
    public static final int INTAKE_ROCK_CYCLES = 5;
    public static final double INTAKE_BACK_FRACTION = 0.4;

    // 均从开闸开始计时，0.2 秒开始送球，0.7 秒关闸停送。
    public static final double SHOOT_FEED_DELAY = 0.2;
    public static final double SHOOT_WAIT = 0.7;
    // 关闸后吸取和传送反转，结束后再离开发射位。
    public static final double KICK_WAIT = 0.3;
}
