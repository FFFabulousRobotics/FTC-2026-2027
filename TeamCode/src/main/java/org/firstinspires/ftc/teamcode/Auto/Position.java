package org.firstinspires.ftc.teamcode.Auto;


import com.pedropathing.geometry.Pose;


public class Position {
    private static final double HALF_LENGTH = 21.0 / 2.54;
    private static final double HALF_WIDTH = 21.1 / 2.54;

    // 己方视角，单位为英寸。NewBee 实测点取自 newbee_positions_1797125340937.csv。
    public static Pose START_POSE_1 = new Pose(56.0020, 8.1425, Math.toRadians(89.999));
    // 车尾贴左墙，车身右侧贴装载区上方胶带的外沿。
    public static Pose START_POSE_2 = new Pose(HALF_LENGTH, 141.5 * 5 / 6 + HALF_WIDTH, 0);

    public static Pose SHOOT_1 = START_POSE_1;
    public static Pose SHOOT_2 = new Pose(64.0863, 131.8458, Math.toRadians(-92.444));
    // 两个路线衔接点未实测，暂用原规划值。
    public static final Pose HIVE_EXIT = new Pose(32, 110, Math.toRadians(270));
    public static final Pose SHOOT_1_PRE = new Pose(56, 18, Math.toRadians(90));

    // 筒口取各自朝上时的中心投影。
    public static final Pose GOAL_1 = new Pose(58, 55, 0);
    public static final Pose GOAL_2 = new Pose(58, 86.5, 0);
    public static final Pose HIVE_CENTER = new Pose(58, 70.75, 0);

    public static Pose getShootTarget(double y) {
        return y > HIVE_CENTER.getY() ? GOAL_2 : GOAL_1;
    }

    public static final Pose FLOWER_1_PRED = new Pose(28.3421, 42.4880, Math.toRadians(-179.727));
    public static final Pose FLOWER_1_INTAKING = new Pose(14.2822, 43.8060, Math.toRadians(177.382));
    public static final Pose FLOWER_2_PRED = new Pose(48.0747, 117.9572, Math.toRadians(87.859));
    public static final Pose FLOWER_2_INTAKING = new Pose(48.7615, 127.9385, Math.toRadians(91.460));
    public static final Pose GARDEN_PRED = new Pose(9.0733, 26.5351, Math.toRadians(-95.964));
    public static final Pose GARDEN_INTAKING = new Pose(8.6769, 15.2861, Math.toRadians(-94.900));

    // PARK1 沿用原规划点，车头朝左墙。
    public static final Pose PARK = new Pose(16.25, 106.13, Math.toRadians(180));
    // 车尾距左墙 4 英寸，车头朝右，车身仍跨过装载区上沿约 2.9 英寸。
    public static final Pose PARK_2 = new Pose(HALF_LENGTH + 4.0, 112.5, 0);

    // 手动 RB 校准，车头朝右，车尾贴左墙，车身左侧贴上墙。
    public static final Pose MANUAL_RESET = new Pose(HALF_LENGTH, 141.5 - HALF_WIDTH, 0);

    // 保留旧路线入口，默认取左墙花。
    public static final Pose FLOWER = FLOWER_1_INTAKING;
    public static final Pose GARDEN = GARDEN_INTAKING;
}
