package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Turret;

/**
 * 云台手动限位记录。左右点动或长按慢移，用肩键分别记下两端的角度和位置。
 * 在正式角度范围和两路舵机可用行程的交集内操作，记录结果仅供本次查看。
 *
 * <p>START 回中后，十字键左右短按走一小格，长按会慢移，按住 A 缓慢回中。
 * 看清机械位置后，用 LB 保存左端、RB 保存右端。两条读数都只留在本次测试里。
 *
 * <p>显示的角度由公共位置减去中心值、再除以比例反算。左右舵机位置还分别叠加了预紧。
 * 允许范围同时受 Turret 的现有限位和舵机行程约束，读数停在边界不能证明找到了物理极限。
 * 先用 TurretZeroTest 核对零位，再比较左右读数。不要靠撞到机械端点来判断角度。
 */
@TeleOp(name = "Turret Limit Test", group = "Test")
public class TurretLimitTest extends OpMode {
    // 点按一次移动的归一化舵机行程
    private static final double STEP = 0.0005;
    // 驱动长按判定及回中速度的秒表
    private final ElapsedTime timer = new ElapsedTime();
    // 左右位置舵机，预紧方向相反
    private Servo left, right;
    // center 为零位，preload 为预紧量，scale 为每度对应行程，position 限制在 min 到 max 之间
    private double center, preload, scale, position, min, max;
    // 上帧时间与允许连续移动的起始时间，单位为秒
    private double lastTime, repeatTime;
    // 上帧方向，用来识别新按下及反向操作
    private int lastDirection;
    // 左右肩键保存的两组角度和指令字符串
    private String leftLimit = "--", rightLimit = "--";

    /** 根据传动比和预紧量求公共可用范围，零位或比例无效时中止初始化。 */
    @Override
    public void init() {
        left = hardwareMap.get(Servo.class, "leftturret");
        right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        center = 0.5 + Turret.TURRET_SERVO_OFFSET;
        preload = Turret.TURRET_SERVO_INTERLOCK_OFFSET;
        scale = Turret.TURRET_ANGLE_SIGN * Turret.TURRET_GEAR_RATIO / Turret.TURRET_SERVO_RANGE_DEG;
        // 将两个角度端点换算到公共舵机位置，方向反转时大小顺序也会互换
        double a = center + Turret.TURRET_MIN_SAFE_ANGLE * scale;
        double b = center + Turret.TURRET_MAX_SAFE_ANGLE * scale;
        min = Math.max(0.01 + Math.abs(preload), Math.min(a, b));
        max = Math.min(0.99 - Math.abs(preload), Math.max(a, b));
        if (!Double.isFinite(scale) || scale == 0 || !(min <= center && center <= max)) {
            throw new IllegalStateException("请检查云台零位、传动比和限位");
        }
        telemetry.addLine("START 时回中，确认云台转动范围内无遮挡");
        telemetry.setMsTransmissionInterval(80);
    }

    /** 回到校准中心并清除上一轮端点读数。 */
    @Override
    public void start() {
        position = center;
        writePosition();
        timer.reset();
        lastTime = 0;
        lastDirection = 0;
        leftLimit = rightLimit = "--";
    }

    /**
     * 处理点动、长按与 A 键缓慢回中，限制位置后允许 LB 和 RB 分别记录左右端点。
     */
    @Override
    public void loop() {
        // 当前秒表读数，用于判断长按是否开始连续移动
        double now = timer.seconds();
        // 限制单帧时间，降低循环卡顿对步长的影响
        double dt = Math.min(now - lastTime, 0.05);
        lastTime = now;
        // 左为正，右为负，同时按下时抵消
        int direction = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        if (gamepad1.a) {
            direction = 0;
            position += Range.clip(center - position, -0.10 * dt, 0.10 * dt);
        } else if (direction != 0) {
            // 根据角度到位置的符号换算实际舵机移动方向
            double sign = direction * Math.signum(scale);
            if (direction != lastDirection) {
                position += sign * STEP;
                repeatTime = now + 0.35;
            } else if (now >= repeatTime) {
                position += sign * 0.05 * dt;
            }
        }
        lastDirection = direction;
        position = Range.clip(position, min, max);
        writePosition();

        if (gamepad1.leftBumperWasPressed()) leftLimit = reading();
        if (gamepad1.rightBumperWasPressed()) rightLimit = reading();
        telemetry.addLine("十字键左右点动 / 长按慢转，按住 A 回中");
        telemetry.addLine("LB 记左限，RB 记右限，接近干涉时松手");
        if (position == min || position == max) telemetry.addLine("已到软件限位");
        telemetry.addData("当前指令角 / 基准位置", reading());
        telemetry.addData("左 / 右舵机指令", "%.4f / %.4f", position + preload, position - preload);
        telemetry.addData("左限", leftLimit);
        telemetry.addData("右限", rightLimit);
        telemetry.update();
    }

    /** 对公共位置分别加减预紧量并写入两路舵机。 */
    private void writePosition() {
        left.setPosition(position + preload);
        right.setPosition(position - preload);
    }

    /** 将当前基准位置反算为角度，返回带符号角度和四位小数的位置。 */
    private String reading() {
        return String.format("%+.2f° / %.4f", (position - center) / scale, position);
    }
}
