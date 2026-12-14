package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Shoot;

/**
 * 手动备用模式。云台固定居中，默认使用固定飞轮和背板参数，双曲线与背板补偿可分别切换。
 * 复用 ManualOpMode 的定位、驾驶、取球和开闸流程，单独接管发射初始化和每帧输出。
 *
 * <p>读这个文件时把 ManualOpMode 放在旁边。父类负责驾驶、起点和吸取，这里只替换带 Override 的部分。
 * initShooter() 把两路云台指令都设为 0.5，之后不跟随目标。切换距离曲线也不会启动自动瞄准。
 *
 * <p>开机时两个开关都关。十字键左在固定档和双曲线之间切换，十字键右单独切换背板补偿。
 * 固定档读 Shoot.STATIC_VELOCITY 和 Board.STATIC_POSITION，双曲线读 Shoot.SHOT_TABLE。
 * 两种模式都保留距离显示，所以移动后 Distance 在变、固定档转速不变是正常现象。
 *
 * <p>核对时先看驾驶站的模式与补偿状态，再看目标转速和板位。切回固定档后，板位取初始化时保存的值。
 * 若希望空闲时也能手调板位，需要先看本类的 updateShooter，父类同名方法在这里已被覆盖。
 */
@TeleOp(name = "Static Manual", group = "Manual")
public class StaticManualOpMode extends ManualOpMode {
    // 十字键左切换，真时根据实时距离查表
    private boolean useCurves;
    // 十字键右切换，真时将开闸计时传给背板
    private boolean compensateBoard;

    /** 清除两个开关，关闭移动预判，保存固定板位并将两个云台舵机置中。 */
    @Override
    protected void initShooter() {
        useCurves = false;
        compensateBoard = false;
        shoot.setShootMode(false);
        board.init(hardwareMap, Board.STATIC_POSITION);

        // Static 直接锁定两只舵机，切换发射模式时不参与自动瞄准。
        // 分别绑定左右舵机，仅在初始化写入中心指令
        Servo left = hardwareMap.get(Servo.class, "leftturret");
        Servo right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        left.setPosition(0.5);
        right.setPosition(0.5);
    }

    /**
     * 根据当前开关选择固定档或双曲线。
     * shotSeconds 只影响补偿，返回实测速度（ticks/s）。
     */
    @Override
    protected double updateShooter(double shotSeconds) {
        if (gamepad1.dpadLeftWasPressed()) useCurves = !useCurves;
        if (gamepad1.dpadRightWasPressed()) compensateBoard = !compensateBoard;
        // 关闭补偿时传零，使背板始终保持当前基准
        double compensationSeconds = compensateBoard ? shotSeconds : 0.0;
        if (useCurves) {
            // 曲线模式的实测速度，背板更新后返回给主循环
            double velocity = shoot.update();
            board.update(compensationSeconds);
            return velocity;
        }
        Shoot.distance();
        board.updateFixed(compensationSeconds);
        return shoot.updateFixed(Shoot.STATIC_VELOCITY);
    }

    /** 在驾驶站显示当前发射档位和补偿开关。 */
    @Override
    protected void addShooterTelemetry() {
        telemetry.addData("发射模式 (十字键左切换)", useCurves ? "双曲线" : "固定");
        telemetry.addData("背板补偿 (十字键右切换)", compensateBoard ? "开" : "关");
    }
}
