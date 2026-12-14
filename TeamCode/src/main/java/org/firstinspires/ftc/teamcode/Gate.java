package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * 封装送球闸门，统一维护开关指令和供手动时序读取的逻辑状态。
 * 只负责闸门动作，开闸后的等待及送球时长由调用者控制。
 *
 * <p>车上的 gate 是一个位置舵机。open() 写开闸位置，close() 写关闸位置，toggle() 在两者间切换。
 * GATE_STATE 回答的是程序上一次让它去哪。舵机需要时间移动，因此写完 open() 不能推断球已经通过。
 *
 * <p>按下右扳机后，ManualIntake 先开闸并启动计时，再等 SHOOT_FEED_DELAY 后让传送电机送球。
 * 如果闸门根本没动，先用 GateTest 按 A 核对名称和行程。
 * 如果开关都对，但送球太早，继续看 TimeConstants 的等待时间。改舵机位置和改时序会影响不同环节。
 */
public class Gate {
    // 硬件名为 gate 的位置舵机
    private Servo gate;

    // 阻挡球进入送球通道的位置
    private double GATE_CLOSE = 0.0;
    // 放行时的舵机位置
    private double GATE_OPEN = 0.3;
    // 最近一次命令是否为开闸，不表示机械到位反馈
    public boolean GATE_STATE = false;

    /** 绑定舵机并将启动状态统一为关闸。 */
    public void init(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(GATE_CLOSE);
        GATE_STATE = false;
    }

    /** 下发放行位置并记录开闸状态。 */
    public void open() {
        gate.setPosition(GATE_OPEN);
        GATE_STATE = true;
    }

    /** 下发阻挡位置并清除开闸状态。 */
    public void close() {
        gate.setPosition(GATE_CLOSE);
        GATE_STATE = false;
    }

    /** 根据当前记录反转闸门位置和状态。 */
    public void toggle() {
        gate.setPosition(GATE_STATE ? GATE_CLOSE : GATE_OPEN);
        GATE_STATE = !GATE_STATE;
    }

    /** 返回用于遥测的开闸状态字符串。 */
    public String state() {
        return GATE_STATE ? "true" : "false";
    }

    /** 返回舵机最后收到的位置指令。 */
    public double position() {
        return gate.getPosition();
    }
}
