package org.firstinspires.ftc.teamcode;

/**
 * 预留的 Limelight 舵机模块。当前文件尚未绑定硬件，也没有执行任何位置控制。
 * 保留类名供后续实现，摄像头的视觉读取逻辑在 Limelight 目录中。
 *
 * <p>在 Java 里，空类可以通过编译。即使创建了它的对象，也不会自动找到配置中的舵机。
 * 当前类没有 init、update 或 Servo 成员。排查现有相机读数时，先看 Limelight 目录和 LimelightTest。
 *
 * <p>以后如果相机支架需要转动，可参考 Gate 的结构。先核对配置名和真实端口，再定义初始位置和可用行程。
 * 还要在使用它的 OpMode 中明确调用初始化与更新。只在 Config 里留下接线记录并不会使舵机动作。
 */
public class LimeLightServo {
    //need tuning
}
