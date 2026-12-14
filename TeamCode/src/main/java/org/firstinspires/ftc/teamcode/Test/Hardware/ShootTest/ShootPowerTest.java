package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shoot;

/**
 * 飞轮开环功率测试，持续送球并观察直接功率控制下的运行情况。
 * 使用无编码器调速模式，便于与固定速度测试分别观察。
 *
 * <p>按 START 后每帧都执行 intake.feed() 和 flywheel.setPower(1.0)，没有等待手柄触发。
 * 这是满功率测试，启动前先确认机构内的球和周围场地情况。
 *
 * <p>RUN_WITHOUT_ENCODER 表示电机不按速度目标闭环调节，仍能通过 getVelocity() 读取编码器。
 * 驾驶站的 velocity 是实际读数，会受负载和电池电压影响。若要看某一个目标能否跟住，换 ShootVelocityTest。
 * 本类 stop() 显式清零的是飞轮，阅读时注意区分手写清理和 SDK 的停机流程。
 */
@Configurable
@TeleOp(name = "Shoot Power Test", group = "Test")
public class ShootPowerTest extends OpMode {
    // 通过 Shoot 公共初始化绑定的飞轮电机
    DcMotorEx flywheel;

    // 运行期间持续送球的机构
    Intake intake = new Intake();

    /** 以开环模式绑定飞轮并初始化传送机构。 */
    @Override
    public void init() {
        flywheel = Shoot.initFlywheel(hardwareMap, DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.init(hardwareMap);
    }

    /** 每帧维持送球并将飞轮功率设为满量程。 */
    @Override
    public void loop() {
        intake.feed();

        flywheel.setPower(1.0);

        telemetry.addData("velocity", flywheel.getVelocity());
        telemetry.update();
    }

    /** 将飞轮功率清零。 */
    @Override
    public void stop() {
        flywheel.setPower(0.0);
    }
}
