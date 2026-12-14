package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest.ShootCurveTest;

/**
 * 测试距离曲线与背板补偿同时工作的效果，固定云台，在 Panel 调整开闸时长和补偿终点。
 * 继承曲线测试的驾驶和定位，单独替换送球与背板更新以便重复对照。
 *
 * <p>这个程序保留飞轮和背板双曲线，但云台两路固定在 0.5。先按 START1 摆好并让车头对正。
 * LT 吸取，RT 启动一轮送球。父类曲线测试默认常开吸取，本类覆盖了这部分，空闲时需要手动吸取。
 *
 * <p>面板 time 是从开闸到关闸的总秒数。前一段给闸门动作，剩余时间才用来改变板位。
 * endPosition 填最终板位。假设起点 0.90，终点 0.80，送球过半时指令约为 0.85。
 * 如果终点填得比起点还大，程序会保持起点。当前轮次锁住终点，改值后等下一次开闸再看。
 * 每次只改一项，连同距离、起始板位和结果一起记。测试参数不会自动覆盖正式 Board。
 */
@Configurable
@TeleOp(name = "Board Compensation Tuner", group = "Tuning")
public class BoardCompensationTuner extends ShootCurveTest {
    // 开闸总时长（秒，含送球前等待）和背板绝对终点。
    // 请求的开闸总时长（秒），包含传送启动延迟
    public static double time = TimeConstants.SHOOT_WAIT;
    // 请求的绝对终点板位，受机械行程和当前起点限制
    public static double endPosition = Board.COMPENSATION_END_POSITION;

    // 空闲时按当前距离取得的起点板位
    private double startPosition;
    // 本轮实际使用的补偿终点，开闸过程中保持不变
    private double shotEnd;

    /** 先初始化父类设备，再将左右云台固定在 0.5。 */
    @Override
    public void init() {
        super.init();
        // 分别绑定两路云台，不进入自动瞄准流程
        Servo left = hardwareMap.get(Servo.class, "leftturret");
        Servo right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        left.setPosition(0.5);
        right.setPosition(0.5);
        telemetry.setMsTransmissionInterval(50);
    }

    /** 刷新起点并显示本测试特有的按键与固定云台状态。 */
    @Override
    public void init_loop() {
        telemetry.addLine(updatePosition() ? "START1 已设置，A 重置定位" : "等待 Pinpoint 就绪");
        telemetry.addLine("双曲线，云台锁定 0.500，LT 吸取，RT 发射");
        telemetry.update();
    }

    /** 空闲时重新取曲线起点并限制终点，开闸后按当前轮次的有效总时间补偿。 */
    @Override
    protected void updateFeedAndBoard() {
        intake.setShootWait(time);
        // 送球控制器返回的本次开闸已经过的秒数
        double dt = intake.update(gamepad1);
        // 手动控制器接受的有效时长，可能与面板请求不同
        double duration = intake.getShootWait();

        // 空闲、开闸瞬间和关闸时取当前距离曲线。送球过程中锁定本次起点和终点。
        if (dt == 0.0 || dt >= duration) {
            board.update();
            startPosition = board.getPosition();
            shotEnd = Math.min(startPosition, Board.clipPosition(endPosition));
        } else {
            board.updateCompensation(dt, duration, shotEnd);
        }

        telemetry.addData("背板起点 / 实际终点", "%.3f / %.3f", startPosition, shotEnd);
        telemetry.addData("总时长 / 送球时长 (s)", "%.2f / %.2f",
                duration, duration - TimeConstants.SHOOT_FEED_DELAY);
    }
}
