package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * 取花舵机的非阻塞控制。展开后由主循环定时切换两个相邻舵机位置，收起后停止摆动。
 * 分开保存机构是否展开和本次摆动所处的相位，避免摆动时误判为收起。
 *
 * <p>先看手柄按一下 Y 之后发生什么。ManualIntake 调用 toggle()，打开时立刻下发 ON_POSITION。
 * 后面的摆动由 update() 推进，每隔 VIBRATE_TIME 秒切换一次，两个间隔才回到原位。
 * 所以只调用 opentheTaker() 一次而不继续调用 update()，机构会展开，但不会来回摆动。
 *
 * <p>改收起角度看 OFF_POSITION，改摆幅看另外两个位置的差，改快慢看 VIBRATE_TIME。
 * 调试用 FlowerTakerTest，那里用 X 切换。先看收起、展开是否到位，再观察一个完整周期。
 * state() 在摆动期间始终表示展开，position() 才能看到两个指令值在变化。
 */
public class FlowerTaker {
    // 对应配置名 flowertaker 的舵机
    private Servo flowerTaker;
    // 从展开或上一次换位开始计时
    private ElapsedTime timer = new ElapsedTime();

    // 收起时的舵机位置
    private double OFF_POSITION = 0.6;
    // 展开及摆回时的基准位置
    private double ON_POSITION = 0.25;
    // 摆动另一端的位置
    private double VIBRATE_POSITION = 0.28;
    // 两次换位之间的秒数，完整往返需要两次换位
    private double VIBRATE_TIME = 0.4;
    // 为真表示机构处于展开模式
    private boolean TAKER_STATE = false;
    // 为真表示本次采用摆动端点
    private boolean VIBRATE = false;

    /** 绑定舵机并收起，清空展开和摆动状态。 */
    public void init(HardwareMap hardwareMap) {
        flowerTaker = hardwareMap.get(Servo.class, "flowertaker");
        flowerTaker.setPosition(OFF_POSITION);
        TAKER_STATE = VIBRATE = false;
    }
    /** 收起机构，同时取消后续定时换位。 */
    public void closetheTaker() {
        flowerTaker.setPosition(OFF_POSITION);
        TAKER_STATE = false;
        VIBRATE = false;
    }

    /** 从展开基准开始新一轮摆动并重置计时。 */
    public void opentheTaker() {
        flowerTaker.setPosition(ON_POSITION);
        TAKER_STATE = true;
        VIBRATE = false;
        timer.reset();
    }

    /** 每帧调用，展开且计时到达间隔时切换一次位置。 */
    public void update() {
        if(TAKER_STATE && timer.seconds() >= VIBRATE_TIME) {//need tuning
            VIBRATE = !VIBRATE;
            flowerTaker.setPosition(VIBRATE ? VIBRATE_POSITION : ON_POSITION);
            timer.reset();
        }
    }

    /** 按展开状态选择收起或打开，适合按键边沿触发。 */
    public void toggle() {
        if(TAKER_STATE) closetheTaker();
        else opentheTaker();
    }

    /** 返回用于遥测的展开状态字符串。 */
    public String state() {
        return TAKER_STATE ? "true" : "false";
    }

    /** 返回最后下发的舵机位置，包含摆动产生的变化。 */
    public double position() {
        return flowerTaker.getPosition();
    }
}
