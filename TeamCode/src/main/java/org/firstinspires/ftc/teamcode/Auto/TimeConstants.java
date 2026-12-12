package org.firstinspires.ftc.teamcode.Auto;

public class TimeConstants {
    // NewBeeAuto：稳速确认、定位或瞄准等待上限、单段路径超时（秒）。
    public static final double SHOOT_STABLE = 0.15;
    public static final double READY_TIMEOUT = 3.0;
    public static final double MOVE_TIMEOUT = 8.0;

    // 单位为秒，分别从到达预备点和吸取点开始计时。
    public static final double INTAKE_PRE_WAIT = 0.1;
    public static final double INTAKE_WAIT = 0.3;

    // 均从开闸开始计时，0.2 秒开始送球，0.6 秒关闸停送。
    public static final double SHOOT_FEED_DELAY = 0.2;
    public static final double SHOOT_WAIT = 0.6;
}
