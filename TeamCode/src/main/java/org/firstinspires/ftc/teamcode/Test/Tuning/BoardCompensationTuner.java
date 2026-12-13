package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest.ShootCurveTest;

@Configurable
@TeleOp(name = "Board Compensation Tuner", group = "Tuning")
public class BoardCompensationTuner extends ShootCurveTest {
    // 开闸总时长（秒，含送球前等待）和背板绝对终点。
    public static double time = TimeConstants.SHOOT_WAIT;
    public static double endPosition = Board.COMPENSATION_END_POSITION;

    private double startPosition;
    private double shotEnd;

    @Override
    public void init() {
        super.init();
        Servo left = hardwareMap.get(Servo.class, "leftturret");
        Servo right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        left.setPosition(0.5);
        right.setPosition(0.5);
        telemetry.setMsTransmissionInterval(50);
    }

    @Override
    public void init_loop() {
        telemetry.addLine(updatePosition() ? "START1 已设置，A 重置定位" : "等待 Pinpoint 就绪");
        telemetry.addLine("双曲线，云台锁定 0.500，LT 吸取，RT 发射");
        telemetry.update();
    }

    @Override
    protected void updateFeedAndBoard() {
        intake.setShootWait(time);
        double dt = intake.update(gamepad1);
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
