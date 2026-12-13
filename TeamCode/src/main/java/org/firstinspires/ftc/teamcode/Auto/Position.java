package org.firstinspires.ftc.teamcode.Auto;


import com.pedropathing.geometry.Pose;


public class Position {
    private static final double HALF_LENGTH = 21.0 / 2.54;
    private static final double HALF_WIDTH = 21.1 / 2.54;
    // Visualizer 上花朵朝场内的外缘距墙约 3.85 in。
    private static final double FLOWER_EDGE = 3.85;

    // 双方共用己方视角的 Visualizer 坐标，单位为英寸。
    public static Pose START_POSE_1 = new Pose(56, 8, Math.toRadians(90));
    // 车尾贴左墙，车身右侧贴装载区上方胶带的外沿。
    public static Pose START_POSE_2 = new Pose(HALF_LENGTH, 141.5 * 5 / 6 + HALF_WIDTH, 0);

    public static Pose SHOOT_1 = START_POSE_1;
    // 从对称点 (60, 133.5) 向场内退 1.5 英寸，避开上边墙。
    public static Pose SHOOT_2 = new Pose(60, 132, Math.toRadians(-90));
    public static final Pose HIVE_EXIT = new Pose(32, 110, Math.toRadians(270));
    public static final Pose SHOOT_1_PRE = new Pose(56, 18, Math.toRadians(90));

    // 筒口取各自朝上时的中心投影。
    public static final Pose GOAL_1 = new Pose(58, 55, 0);
    public static final Pose GOAL_2 = new Pose(58, 86.5, 0);
    public static final Pose HIVE_CENTER = new Pose(58, 70.75, 0);

    public static Pose getShootTarget(double y) {
        return y > HIVE_CENTER.getY() ? GOAL_2 : GOAL_1;
    }

    // 两处吸取终点都让车头距花朵外缘留出 1 in，给停车滑移留余量。
    private static final double FLOWER_CLEARANCE_IN = 1.0;
    private static final double FLOWER_INTAKE_FROM_WALL = FLOWER_EDGE + HALF_LENGTH + FLOWER_CLEARANCE_IN;
    private static final double FLOWER_PRE_FROM_WALL = 25.0;
    public static final Pose FLOWER_1_PRED = new Pose(FLOWER_PRE_FROM_WALL, 47.17, Math.toRadians(180));
    public static final Pose FLOWER_1_INTAKING = new Pose(FLOWER_INTAKE_FROM_WALL, FLOWER_1_PRED.getY(), FLOWER_1_PRED.getHeading());
    public static final Pose FLOWER_2_PRED = new Pose(47.17, 141.5 - FLOWER_PRE_FROM_WALL, Math.toRadians(90));
    public static final Pose FLOWER_2_INTAKING = new Pose(FLOWER_2_PRED.getX(), 141.5 - FLOWER_INTAKE_FROM_WALL, FLOWER_2_PRED.getHeading());
    public static final Pose GARDEN_PRED = new Pose(8.75, 16.75, Math.toRadians(-90));
    public static final Pose GARDEN_INTAKING = new Pose(8.75, 8.75, Math.toRadians(-90));

    // 己方装载区，车头进入约 3 英寸。
    public static final Pose PARK = new Pose(16.25, 106.13, Math.toRadians(180));
    // 车尾距左墙 4 英寸，车头朝右，车身仍跨过装载区上沿约 2.9 英寸。
    public static final Pose PARK_2 = new Pose(HALF_LENGTH + 4.0, 112.5, 0);

    // 手动 RB 校准，车头朝右，车尾贴左墙，车身左侧贴上墙。
    public static final Pose MANUAL_RESET = new Pose(HALF_LENGTH, 141.5 - HALF_WIDTH, 0);

    // 保留旧路线入口，默认取左墙花。
    public static final Pose FLOWER = FLOWER_1_INTAKING;
    public static final Pose GARDEN = GARDEN_INTAKING;
}
