package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Gate;

/**
 * 独立验证闸门开关方向及舵机指令位置。
 * 每次按键只切换一次，方便在两个位置分别观察机构。
 *
 * <p>先看初始化后闸门是否关闭，再按 A 放开，观察是否只切换一次。再按 A 应该回到原位。
 * gamepad1.aWasPressed() 检查的是按下瞬间，所以按住不放不会每帧来回切换。
 *
 * <p>状态显示来自 Gate 记住的开关指令。是否真的能让球通过，还需要对照机构观察。
 * 开关位置在 Gate 里改。测试没有启动吸取和传送，因此看不到正式程序里开闸后的延迟。
 */
@TeleOp(name = "Gate Test", group = "Test")
public class GateTest extends OpMode {

    // 封装舵机与开关状态的闸门实例
    Gate gate = new Gate();

    /** 绑定闸门并以关闭状态开始。 */
    @Override
    public void init() {
        gate.init(hardwareMap);
    }

    /** A 键切换开关并在驾驶站显示结果。 */
    @Override
    public void loop() {
        if(gamepad1.aWasPressed()) gate.toggle();

        telemetry.addData("State", gate.state());
        telemetry.addData("Position", gate.position());
        telemetry.update();
    }
}
