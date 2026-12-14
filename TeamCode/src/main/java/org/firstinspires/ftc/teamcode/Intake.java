package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 协调入口吸取电机与内部传送电机，供手动、自动和测试程序复用。
 * 每个动作都明确写入两台电机的功率，动作持续时间由外层状态机负责。
 *
 * <p>先认清两台电机。球先经过入口 INTAKE，再由 TRANS 向里送。
 * intake() 两台一起转，intakeOnly() 只转入口，kick() 两台一起反转，stop() 两台停。
 * feed() 现在和 intake() 输出相同，保留两个名字是为了让调用处能读出当时在收球还是送球。
 *
 * <p>一次 setPower 会持续影响输出，直到下一条命令改变它。这里没有计时，也没有球数检测。
 * 要查为什么只反转一小段时间，手动看 ManualIntake，自动看 NewBeeAuto 的 KICK 分支。
 * 换线后可用 IntakeTest 分别按住 X、Y，看两路方向能否配合。
 */
public class Intake {
    // 入口电机的正向功率，反转时取相反数
    public static final double MAX_POWER = 1.0;

    // intake 负责入口吸入，trans 负责把球向内部输送
    private DcMotorEx intake, trans;

    /** 从 INTAKE 和 TRANS 两个配置项取电机，初始化后先停转。 */
    public void init(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "INTAKE");
        trans = hardwareMap.get(DcMotorEx.class, "TRANS");
        stop();
    }

    /** 同时启动吸取与传送，把球送入机构。 */
    public void intake() {
        intake.setPower(MAX_POWER);
        trans.setPower(1.0);
    }

    /** 保持入口吸取，暂停传送，供开闸等待阶段使用。 */
    public void intakeOnly() {
        intake.setPower(MAX_POWER);
        trans.setPower(0.0);
    }

    /** 送球阶段让两台电机正转，当前输出与正常吸取相同。 */
    public void feed() {
        intake.setPower(MAX_POWER);
        trans.setPower(1.0);
    }

    /** 同时清零两路输出。 */
    public void stop() {
        intake.setPower(0.0);
        trans.setPower(0.0);
    }

    /** 两路一起反向运行，直到调用者切换动作或停止。 */
    public void kick() {
        intake.setPower(-MAX_POWER);
        trans.setPower(-1.0);
    }
}
