package org.firstinspires.ftc.teamcode.Config;

/**
 * 团队硬件接线与手柄布局备忘，供核对 Control Hub、Expansion Hub 和舵机端口使用。
 * 只记录配置名称和端口对应关系。运行时的硬件绑定由各机构的 init 方法完成。
 *
 * <p>接手一台车，先学会从代码追到插头。以左前轮为例，Drive.init() 里用字符串 lf 找电机。
 * 在机器人配置界面找到同名设备，再沿下面的端口表去核对实际接线。设备名称区分大小写。
 *
 * <p>四个轮子的缩写里，l 和 r 表示左右，f 和 b 表示前后。INTAKE 和 TRANS 分别对应入口和传送。
 * 不同 Hub 可以各有一个 0 号口，先看设备类型和所在 Hub，再看端口号。
 * 换端口后要同步检查实际接线、RC 配置和这里的备忘。只编辑注释不会改变机器人行为。
 * 手柄图只标物理键位。想知道按键做什么，接着读 ManualOpMode 和 ManualIntake。
 */
public class Config {

    /**
     * Control Hub
     * Motor:
     * 0 lf
     * 1 rf
     * 2 lb
     * 3 rb
     *
     * Expansion Hub
     * Motor:
     * 1 INTAKE
     * 2 TRANS
     * 3 flywheel
     *
     * Servo Hub:
     * 0 gate
     * 1 leftturret
     * 2 rightturret
     * 3 flowertaker
     * 4 limelight
     * 5 board
     *
     *
     * Gamepad:
     *    y
     *  x   a
     *    b
     *
     *
     */

}
