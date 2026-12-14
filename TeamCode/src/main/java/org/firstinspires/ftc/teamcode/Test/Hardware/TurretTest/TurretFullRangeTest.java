package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Turret;

/**
 * 在配置的云台角度区间内完成左端、右端、左端的单次往返测试。
 * 按经过时间推进指令角，端点停留便于观察，按 B 可停止推进并保持现有指令。
 *
 * <p>INIT 从上一组舵机指令估算角度。START 后先到左端，再到右端，最后回到左端并保持。
 * 程序会自己移动，首次运行先确认软件端点与线束余量。按 B 会结束推进并停留在当前命令位置。
 *
 * <p>每帧移动量由角速度乘时间算出。比如一帧很慢，最多按 0.05 秒计算，避免一次跨太大。
 * 改移动快慢看 SPEED_DEG_S，改端点停留看 HOLD_S。左右端点来自 Turret 的现有限位。
 * 看到往返完成只说明指令发送结束，实际是否顺畅需要看机构。要逐点记录左右界限去 TurretLimitTest。
 */
@TeleOp(name = "Turret Full Range Test", group = "Test")
public class TurretFullRangeTest extends OpMode {
    // 指令角变化速率（度每秒）
    private static final double SPEED_DEG_S = 40.0;
    // 抵达端点后暂停的秒数
    private static final double HOLD_S = 0.5;
    // 顺序对应靠左、转右、返回左侧的阶段名称
    private static final String[] STAGES = {"就位到左限", "左限 → 右限", "右限 → 左限"};
    // 复用正式双舵机映射及角度限制
    private final Turret turret = new Turret();
    // 从 START 起累计的单调秒表
    private final ElapsedTime timer = new ElapsedTime();
    // left、right 和 angle 均为度，lastTime 和 holdUntil 分别是上帧时间和停留截止秒数
    private double left, right, angle, lastTime, holdUntil;
    // 正在执行的阶段下标，等于数组长度时不再运动
    private int stage;
    // 驾驶站显示的运动、停留或中止原因
    private String status;

    /** 仅读取双舵机已有指令估计初始角，并取出左右软件限位。 */
    @Override
    public void init() {
        angle = turret.initServos(hardwareMap);
        left = Turret.TURRET_MAX_SAFE_ANGLE;
        right = Turret.TURRET_MIN_SAFE_ANGLE;
        telemetry.addLine("START 后左限 → 右限 → 左限，仅一次，B 中止");
        telemetry.addData("左限 / 右限", "%+.2f° / %+.2f°", left, right);
        telemetry.setMsTransmissionInterval(80);
    }

    /** 清零时钟与阶段计数，第一段先向左端移动。 */
    @Override
    public void start() {
        timer.reset();
        lastTime = holdUntil = 0;
        stage = 0;
        status = STAGES[stage];
    }

    /** 按剩余角差限制本帧步长，到达端点后暂停，拒绝写入或按下 B 时终止。 */
    @Override
    public void loop() {
        // 相对启动时间（秒）
        double now = timer.seconds();
        // 单帧最多按 50 毫秒计算位移，减少长帧导致的跳变
        double step = SPEED_DEG_S * Math.min(now - lastTime, 0.05);
        lastTime = now;
        if (stage < STAGES.length) {
            if (gamepad1.b) {
                status = "已中止，保持当前指令";
                stage = STAGES.length;
            } else if (now >= holdUntil) {
                // 中间一段去右端，首尾两段去左端
                double target = stage == 1 ? right : left;
                // 沿目标方向走一步，最后一步截到端点
                double next = angle < target ? Math.min(target, angle + step) : Math.max(target, angle - step);
                if (!turret.commandTurretAngle(next)) {
                    status = "指令超限，已中止";
                    stage = STAGES.length;
                } else {
                    status = STAGES[stage];
                    angle = next;
                    if (angle == target) {
                        stage++;
                        holdUntil = now + HOLD_S;
                        status = stage == STAGES.length ? "往返完成，保持左限" : "端点停留";
                    }
                }
            }
        }

        telemetry.addLine(status);
        telemetry.addData("指令角 / 基准位置", "%+.2f° / %.4f", angle, turret.getLastServoPosition());
        telemetry.addData("左 / 右舵机指令", "%.4f / %.4f",
                turret.getLastServo1Position(), turret.getLastServo2Position());
        telemetry.update();
    }
}
