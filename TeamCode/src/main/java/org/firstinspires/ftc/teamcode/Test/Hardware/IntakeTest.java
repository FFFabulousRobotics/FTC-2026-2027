package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Intake;

/**
 * 独立测试吸取和传送两路电机的正向、反向及停止。
 * 按住按键时维持动作，松开时停止，便于核对传送方向。
 *
 * <p>按住 X 时调用 intake()，松开两键后调用 stop()，按住 Y 调用 kick()。
 * 这里每一帧都读按键当前状态，适合短按观察方向，和 GateTest 那种按一次切换的用法不同。
 *
 * <p>先分别观察入口轮和内部传送带。两台电机都在转，也可能因为实际方向不配合而送不进去。
 * 若只有一台响应，按 Intake.init() 中的 INTAKE 和 TRANS 对照配置。这个入口没有操作闸门或取花器。
 */
@TeleOp(name = "Intake Test", group = "Test")
public class IntakeTest extends OpMode {

    // 两台电机共用的动作封装
    Intake intake = new Intake();

    /** 绑定两路电机，默认停止。 */
    @Override
    public void init() {
        intake.init(hardwareMap);
    }

    /** X 正转，Y 反转，同时按下时优先正转。 */
    @Override
    public void loop() {
        if(gamepad1.x) intake.intake();
        else if(gamepad1.y) intake.kick();
        else intake.stop();

        telemetry.addData("State", gamepad1.x ? "Intake" : gamepad1.y ? "Kick" : "Stop");
        telemetry.update();
    }

    /** 退出时停止两路输出。 */
    @Override
    public void stop() {
        intake.stop();
    }
}
