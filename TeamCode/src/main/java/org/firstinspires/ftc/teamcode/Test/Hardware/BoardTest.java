package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.Board;

/**
 * 单独检查背板舵机行程，以固定步长调整位置并沿用正式程序的机械限位。
 * 直接向舵机写入位置，不经过距离查表和送球补偿。
 *
 * <p>在驾驶站选 Board Test。INIT 时会先写入初值，START 后按一次 Y 加一档，按一次 A 减一档。
 * position → Board.clipPosition() → board.setPosition()，每次都先限制范围再写给舵机。
 *
 * <p>观察同样一步对应的实际移动方向，记下指令值与板的姿态。到端点后继续按，读数会保持在限位。
 * 数值变化而机构没动时，先核对配置名和机械连接。这里不读取定位，也不验证飞轮转速是否合适。
 */
@Configurable
@TeleOp(name = "Board Test", group = "Test")
public class BoardTest extends OpMode {
    // 初始化请求的位置，写入前会限制到允许区间
    public static double INITIAL_POSITION = Board.BOARD_INIT_POSITION;
    // 每次按键边沿改变的归一化位置量
    private static final double POSITION_STEP = 0.01;
    // 单测绑定的背板舵机
    private Servo board;
    // 限幅后实际请求的位置
    private double position;

    /** 绑定舵机并写入初值，在 INIT 阶段显示允许范围。 */
    @Override
    public void init() {
        board = hardwareMap.get(Servo.class, "board");
        board.setDirection(Servo.Direction.FORWARD);
        position = Board.clipPosition(INITIAL_POSITION);
        board.setPosition(position);
        showTelemetry();
    }

    /** 每按一次 Y 增加一档，A 减少一档，限幅后写入。 */
    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) position += POSITION_STEP;
        if (gamepad1.aWasPressed()) position -= POSITION_STEP;
        position = Board.clipPosition(position);
        board.setPosition(position);
        showTelemetry();
    }

    /** 显示当前指令和允许范围，辅助核对机械位置。 */
    private void showTelemetry() {
        telemetry.addLine("Y（上）位置 +0.01，A（下）位置 -0.01，松开保持");
        telemetry.addData("Board command", "%.3f (%.2f ~ %.2f)", position,
                Board.BOARD_MIN_POSITION, Board.BOARD_INIT_POSITION);
        telemetry.addData("Current Position", board.getPosition());
        telemetry.update();
    }
}
