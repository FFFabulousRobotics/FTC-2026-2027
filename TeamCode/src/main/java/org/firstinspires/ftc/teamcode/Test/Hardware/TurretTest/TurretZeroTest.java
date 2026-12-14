package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Turret;

/**
 * 云台中心位置校准，保持两侧预紧差不变，微调公共零位。
 * 只在本次测试中调整 offset，便于记录机械正中对应的指令。
 *
 * <p>初始化时双舵机就会写入居中指令。十字键左、右每次分别增加、减少 0.0005，按 A 清零。
 * 先找车身的正前方基准线，再小步调到云台和这条线平行，记录最后的 offset。
 *
 * <p>公共零位等于 0.5 加 offset。左右各加减一个 preload，所以居中时两路指令通常不相等。
 * 确认结果后核对 Turret.TURRET_SERVO_OFFSET。测试只改本地变量，重新进入仍从正式参数开始。
 * Static 手动直接写两路 0.5，不调用这里的零位换算。
 */
@TeleOp(name = "Turret Zero Test", group = "Test")
public class TurretZeroTest extends OpMode {

    // 采用相同方向定义的左右舵机
    private Servo leftturret, rightturret;
    // 相对归一化中点 0.5 的共同偏移
    private double offset;

    /** 绑定双舵机，加载现有中心偏置并下发居中指令。 */
    @Override
    public void init() {
        leftturret = hardwareMap.get(Servo.class, "leftturret");
        rightturret = hardwareMap.get(Servo.class, "rightturret");
        leftturret.setDirection(Servo.Direction.FORWARD);
        rightturret.setDirection(Servo.Direction.FORWARD);
        offset = Turret.TURRET_SERVO_OFFSET;
        setCenter();
    }

    /** 十字键左加、右减，每次改变 0.0005，按 A 将偏移清零。 */
    @Override
    public void loop() {
        if(gamepad1.dpadLeftWasPressed()) offset += 0.0005;
        if(gamepad1.dpadRightWasPressed()) offset -= 0.0005;
        if(gamepad1.aWasPressed()) offset = 0;
        setCenter();
    }

    /** 给左右预紧留出行程后限制偏移，并将共同中心写入两侧。 */
    private void setCenter() {
        // 正负对称施加的预紧量
        double preload = Turret.TURRET_SERVO_INTERLOCK_OFFSET;
        // 在两端保留余量后允许的最大中心偏移
        double limit = 0.49 - Math.abs(preload);
        offset = Range.clip(offset, -limit, limit);
        // 两路舵机指令的平均值
        double center = 0.5 + offset;
        leftturret.setPosition(center + preload);
        rightturret.setPosition(center - preload);

        telemetry.addLine("D-pad Left +0.0005 / Right -0.0005 / A reset");
        telemetry.addData("TURRET_SERVO_OFFSET", "%.4f", offset);
        telemetry.addData("Center", "%.4f", center);
        telemetry.addData("Left / Right", "%.4f / %.4f", center + preload, center - preload);
        telemetry.update();
    }
}
