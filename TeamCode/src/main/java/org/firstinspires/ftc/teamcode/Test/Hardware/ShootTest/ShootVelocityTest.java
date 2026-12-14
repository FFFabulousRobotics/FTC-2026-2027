package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shoot;

/**
 * 验证固定目标速度下的飞轮闭环，并在连续送球时观察编码器读数。
 * 绕过场地距离曲线，直接比较目标和实测转速。
 *
 * <p>按 START 后持续送球并反复调用 updateFixed(TARGET)，无需先开双曲线或建立坐标。
 * 目标以 ticks/s 表示，驾驶站另一项是编码器当前读数。先等升速结束，再观察负载变化时能否恢复。
 *
 * <p>要比较不同轮次，记录同一目标下的电压和稳定读数。一次循环里碰巧相等，不能说明整个过程都稳定。
 * 调固定目标看 TARGET，查速度控制参数看 Shoot.initFlywheel，想观察开环输出换 ShootPowerTest。
 */
@Configurable
@TeleOp(name = "Shoot Velocity Test", group = "Test")
public class ShootVelocityTest extends OpMode {
    // 固定速度指令，单位为编码器 ticks/s
    private static double TARGET = 1500;
    // 使用正式速度控制参数的飞轮封装
    private final Shoot shoot = new Shoot();

    // 测试时持续正转的吸取与传送机构
    Intake intake = new Intake();

    /** 初始化速度闭环及送球电机。 */
    @Override
    public void init() {
        shoot.init(hardwareMap);

        intake.init(hardwareMap);
    }

    /** 保持送球，写入目标并同时显示实测值。 */
    @Override
    public void loop() {
        intake.feed();
        // 本次写入目标后读取的编码器速度（ticks/s）
        double measuredSpeed = shoot.updateFixed(TARGET);
        telemetry.addData("Target / actual (ticks/s)", "%.0f / %.1f", TARGET, measuredSpeed);
        telemetry.update();
    }

    /** 停止飞轮并禁用飞轮电机输出。 */
    @Override
    public void stop() {
        shoot.stop();
    }
}
