package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Turret Limit Test", group = "Test")
public class TurretLimitTest extends OpMode {
    private static final double STEP = 0.0005;
    private final ElapsedTime timer = new ElapsedTime();
    private Servo left, right;
    private double center, preload, scale, position, min, max;
    private double lastTime, repeatTime;
    private int lastDirection;
    private String leftLimit = "--", rightLimit = "--";

    @Override
    public void init() {
        left = hardwareMap.get(Servo.class, "leftturret");
        right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        center = 0.5 + Turret.TURRET_SERVO_OFFSET;
        preload = Turret.TURRET_SERVO_INTERLOCK_OFFSET;
        scale = Turret.TURRET_ANGLE_SIGN * Turret.TURRET_GEAR_RATIO / Turret.TURRET_SERVO_RANGE_DEG;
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

    @Override
    public void start() {
        position = center;
        writePosition();
        timer.reset();
        lastTime = 0;
        lastDirection = 0;
        leftLimit = rightLimit = "--";
    }

    @Override
    public void loop() {
        double now = timer.seconds();
        double dt = Math.min(now - lastTime, 0.05);
        lastTime = now;
        int direction = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
        if (gamepad1.a) {
            direction = 0;
            position += Range.clip(center - position, -0.10 * dt, 0.10 * dt);
        } else if (direction != 0) {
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

    private void writePosition() {
        left.setPosition(position + preload);
        right.setPosition(position - preload);
    }

    private String reading() {
        return String.format("%+.2f° / %.4f", (position - center) / scale, position);
    }
}
