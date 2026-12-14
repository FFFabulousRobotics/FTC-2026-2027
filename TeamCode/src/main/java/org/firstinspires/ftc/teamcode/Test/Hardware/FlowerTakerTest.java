package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FlowerTaker;

/**
 * 取花器单测，观察展开、周期摆动及收起动作。
 * 用单个按键验证取花器内部的非阻塞计时。
 *
 * <p>INIT 收起，按一次 X 展开，再按一次 X 收起。这里用 X，正式手动在 ManualIntake 里用 Y。
 * toggle() 只负责切换模式，loop 每一帧还要调用 update()，到时间才会在两个位置之间切换。
 *
 * <p>要判断是否正常，展开后观察至少一次完整往返，看看开关状态是否一直保持展开。
 * 若只能展开却不摆动，去 FlowerTaker 核对两个端点和换位时间。退出测试会主动收起。
 */
@TeleOp(name = "FlowerTaker Test", group = "Test")
public class FlowerTakerTest extends OpMode {

    // 持有舵机与摆动计时的取花器实例
    FlowerTaker flowerTaker = new FlowerTaker();

    /** 初始化并收起取花器。 */
    @Override
    public void init() {
        flowerTaker.init(hardwareMap);
    }

    /** X 键边沿切换展开状态，持续刷新摆动逻辑及遥测。 */
    @Override
    public void loop() {
        if(gamepad1.xWasPressed()) flowerTaker.toggle();
        flowerTaker.update();

        telemetry.addData("State", flowerTaker.state());
        telemetry.addData("Position", flowerTaker.position());
        telemetry.update();
    }

    /** 停止测试时取消摆动并收起。 */
    @Override
    public void stop() {
        flowerTaker.closetheTaker();
    }
}
