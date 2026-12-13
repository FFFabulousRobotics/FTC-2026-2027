package org.firstinspires.ftc.teamcode.Auto;

public class TimeConstants {
    // NewBee 系列在 START 后仅为预装球预热一次（秒）。
    public static final double FLYWHEEL_WARMUP = 3.0;

    // 自动到达发射位后固定停留，再开闸（秒）。
    public static final double SHOOT_PRE_WAIT = 0.15;

    // 单位为秒，分别从到达预备点和吸取点开始计时。
    public static final double INTAKE_PRE_WAIT = 0.1;
    public static final double INTAKE_WAIT = 0.3;

    // 均从开闸开始计时，0.2 秒开始送球，0.7 秒关闸停送。
    public static final double SHOOT_FEED_DELAY = 0.2;
    public static final double SHOOT_WAIT = 0.7;
}
