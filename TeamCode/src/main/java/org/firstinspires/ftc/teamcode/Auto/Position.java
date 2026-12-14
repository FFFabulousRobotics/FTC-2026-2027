package org.firstinspires.ftc.teamcode.Auto;


import com.pedropathing.geometry.Pose;


/**
 * 集中管理己方视角的场地坐标。位置以英寸计，Pose 的航向以弧度计，车头朝右为零。
 * 区分机器人中心位姿和固定目标坐标。自动路径、手动校准和距离计算共用这些基准。
 *
 * <p>读一个 Pose 要分清三件事。X 和 Y 表示场地上的位置，heading 表示车头朝向。
 * 这里的路径点通常指车身中心。比如车尾贴左墙时，中心 X 仍有半个车长，不能填零。
 * 用角度量航向时先 Math.toRadians，给驾驶站显示时再 Math.toDegrees。
 *
 * <p>按用途找坐标
 *   START_POSE 是开局摆车基准，SHOOT 是车停下投球的位置，GOAL 是球要到的目标。
 *   PRED 是开始低速接近的预备点，INTAKING 是接近结束时的参考点。
 *   MANUAL_RESET 只在实车贴好两面墙后使用，否则会把当前车位写成角落。
 *
 * <p>换车架或改装吸口后，可用 AutoPositionTuner 记录新点，再核对 Visualizer 和实际车身边缘。
 * 只改一个点时要检查从它出发、到它结束的两段路线，曲线中间的控制点可能仍保留旧形状。
 */
public class Position {
    // 车长的一半，从厘米换成英寸，用于车尾贴墙时推算中心 X
    private static final double HALF_LENGTH = 21.0 / 2.54;
    // 车宽的一半，用于侧面贴墙或贴线时推算中心 Y
    private static final double HALF_WIDTH = 21.1 / 2.54;

    // 己方视角，单位为英寸。NewBee 实测点取自 newbee_positions_1797125340937.csv。
    // NewBee 起点，也是无自动记录时的手动初始参考
    public static Pose START_POSE_1 = new Pose(56.0020, 8.1425, Math.toRadians(89.999));
    // 车尾贴左墙，车身右侧贴装载区上方胶带的外沿。
    public static Pose START_POSE_2 = new Pose(HALF_LENGTH, 141.5 * 5 / 6 + HALF_WIDTH, 0);

    // 加载类时与第一起点引用同一位姿，起步即可发射
    public static Pose SHOOT_1 = START_POSE_1;
    // 双花路线共同使用的返程发射位
    public static Pose SHOOT_2 = new Pose(64.0863, 131.8458, Math.toRadians(-92.444));
    // 两个路线衔接点未实测，暂用原规划值。
    // 左花返程绕开蜂巢的衔接点
    public static final Pose HIVE_EXIT = new Pose(32, 110, Math.toRadians(270));
    // Garden 返程进入第一发射位前的对正点
    public static final Pose SHOOT_1_PRE = new Pose(56, 18, Math.toRadians(90));

    // 筒口取各自朝上时的中心投影。
    // 靠近较小 Y 一侧的目标中心
    public static final Pose GOAL_1 = new Pose(58, 55, 0);
    // 靠近较大 Y 一侧的目标中心
    public static final Pose GOAL_2 = new Pose(58, 86.5, 0);
    // 两目标之间的参考中心，其 Y 坐标作为选框分界
    public static final Pose HIVE_CENTER = new Pose(58, 70.75, 0);

    /** 根据机器人场地坐标 y（英寸）返回目标。恰在分界线上时选择 GOAL_1。 */
    public static Pose getShootTarget(double y) {
        return y > HIVE_CENTER.getY() ? GOAL_2 : GOAL_1;
    }

    // 左墙花的减速对正位
    public static final Pose FLOWER_1_PRED = new Pose(28.3421, 42.4880, Math.toRadians(-179.727));
    // 左墙花直线驶入的终点和往复参考点
    public static final Pose FLOWER_1_INTAKING = new Pose(14.2822, 43.8060, Math.toRadians(177.382));
    // 前方花的绕行终点，朝向吸取方向
    public static final Pose FLOWER_2_PRED = new Pose(48.0747, 117.9572, Math.toRadians(87.859));
    // 前方花近端的吸取参考点
    public static final Pose FLOWER_2_INTAKING = new Pose(48.7615, 127.9385, Math.toRadians(91.460));
    // 地面取球前的对正位，返程也先退回此处
    public static final Pose GARDEN_PRED = new Pose(9.0733, 26.5351, Math.toRadians(-95.964));
    // Garden 地面球的吸取参考点
    public static final Pose GARDEN_INTAKING = new Pose(8.6769, 15.2861, Math.toRadians(-94.900));

    // PARK1 沿用原规划点，车头朝左墙。
    public static final Pose PARK = new Pose(16.25, 106.13, Math.toRadians(180));
    // 车尾距左墙 4 英寸，车头朝右，车身仍跨过装载区上沿约 2.9 英寸。
    public static final Pose PARK_2 = new Pose(HALF_LENGTH + 4.0, 112.5, 0);

    // 手动 RB 校准，车头朝右，车尾贴左墙，车身左侧贴上墙。
    public static final Pose MANUAL_RESET = new Pose(HALF_LENGTH, 141.5 - HALF_WIDTH, 0);

    // 保留旧路线入口，默认取左墙花。
    public static final Pose FLOWER = FLOWER_1_INTAKING;
    // 旧代码中的地面取球点别名
    public static final Pose GARDEN = GARDEN_INTAKING;
}
