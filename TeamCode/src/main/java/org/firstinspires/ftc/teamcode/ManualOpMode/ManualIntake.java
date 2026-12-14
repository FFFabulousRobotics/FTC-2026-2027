package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;

/**
 * 手动吸取和开闸时序。组合取花器、闸门及传送电机，向背板提供同一轮发射的时间。
 * 通过手柄按键边沿开始一个周期，后续动作由循环计时推进，期间底盘仍可响应摇杆。
 *
 * <p>这是右扳机到送球动作之间的控制流程。读 update 时先判断 gate.GATE_STATE，理解两条分支。
 * 闸门关闭时，RT 的按下边沿开启一次发射。没按 RT 时，LT 吸取，LB 反转，Y 独立切换取花器。
 * 闸门打开时，先给舵机留时间，再执行 feed()，到 shootWait 自动关闸。
 *
 * <p>一次按键只开一轮。WasPressed 看刚按下的那一帧，持续按住和每帧都触发是两种不同的行为。
 * update 的返回值是开闸后的秒数，ManualOpMode 把它传给 Board，两个机构才能对齐。
 *
 * <p>如果测试程序一启动就吸球，检查调用者有没有传 continuousIntake=true。
 * 这会改变空闲和等待期间的电机行为。调总时长用 setShootWait，开闸后再改会等到下一轮才生效。
 */
public class ManualIntake {
    // Y 键切换展开状态的取花器
    private final FlowerTaker flowerTaker = new FlowerTaker();
    // 以闸门的逻辑状态标记是否进入发射计时
    private final Gate gate = new Gate();
    // 执行吸入、仅吸入、传送、反转和停止
    private final Intake intake = new Intake();
    // 每次右扳机触发开闸时重新计时
    private final ElapsedTime timer = new ElapsedTime();
    // 本轮开闸总秒数，包含送球前的机械等待
    private double shootWait = TimeConstants.SHOOT_WAIT;

    /** 初始化三套机构，并在每次进入程序时恢复默认开闸时长。 */
    public void init(HardwareMap hardwareMap) {
        flowerTaker.init(hardwareMap);
        gate.init(hardwareMap);
        intake.init(hardwareMap);
        shootWait = TimeConstants.SHOOT_WAIT;
    }

    /**
     * 开闸后锁定本次时长，Panel 修改从下一次发射生效。
     * 仅关闸时接受新时长 seconds，输入非有限值或未超过送球延迟时使用默认值。
     */
    public void setShootWait(double seconds) {
        if (gate.GATE_STATE) return;
        shootWait = Double.isFinite(seconds) && seconds > TimeConstants.SHOOT_FEED_DELAY
                ? seconds : TimeConstants.SHOOT_WAIT;
    }

    /** 返回实际采用的开闸总秒数，供背板同步计时。 */
    public double getShootWait() {
        return shootWait;
    }

    /**
     * 返回本次开闸后的秒数，空闲时为 0。
     * 使用按需吸取模式处理手柄，返回本轮开闸已用秒数。
     */
    public double update(Gamepad gamepad) {
        return update(gamepad, false);
    }

    /**
     * 右扳机开始发射，左扳机吸取，左肩键反转。
     * continuousIntake 为真时空闲也吸取。
     * 返回开闸秒数，空闲分支返回零。
     */
    public double update(Gamepad gamepad, boolean continuousIntake) {
        flowerTaker.update();
        if(gamepad.yWasPressed()) flowerTaker.toggle();

        if(!gate.GATE_STATE) {
            if(gamepad.rightTriggerWasPressed()) {
                timer.reset();
                if(continuousIntake) intake.intakeOnly();
                else intake.stop();
                gate.open();
            }
            else if(gamepad.left_trigger_pressed) intake.intake();
            else if(gamepad.left_bumper) intake.kick();
            else if(continuousIntake) intake.intake();
            else intake.stop();
            return 0.0;
        }

        // 同一帧只读一次计时，关闸帧仍将该时间交给背板做复位判断
        double dt = timer.seconds();
        if(dt >= shootWait) {
            gate.close();
            if(continuousIntake) intake.intake();
            else intake.stop();
        }
        else if(dt >= TimeConstants.SHOOT_FEED_DELAY) {
            intake.feed();
        }
        return dt;
    }

    /** 停止两台电机、关闭闸门并收起取花器。 */
    public void stop() {
        intake.stop();
        gate.close();
        flowerTaker.closetheTaker();
    }
}
