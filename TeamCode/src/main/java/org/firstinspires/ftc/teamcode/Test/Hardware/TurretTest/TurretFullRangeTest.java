package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Turret Full Range Test", group = "Test")
public class TurretFullRangeTest extends OpMode {
    private static final double SPEED_DEG_S = 40.0;
    private static final double HOLD_S = 0.5;
    private static final String[] STAGES = {"就位到左限", "左限 → 右限", "右限 → 左限"};
    private final Turret turret = new Turret();
    private final ElapsedTime timer = new ElapsedTime();
    private double left, right, angle, lastTime, holdUntil;
    private int stage;
    private String status;

    @Override
    public void init() {
        angle = turret.initServos(hardwareMap);
        left = Turret.TURRET_MAX_SAFE_ANGLE;
        right = Turret.TURRET_MIN_SAFE_ANGLE;
        telemetry.addLine("START 后左限 → 右限 → 左限，仅一次，B 中止");
        telemetry.addData("左限 / 右限", "%+.2f° / %+.2f°", left, right);
        telemetry.setMsTransmissionInterval(80);
    }

    @Override
    public void start() {
        timer.reset();
        lastTime = holdUntil = 0;
        stage = 0;
        status = STAGES[stage];
    }

    @Override
    public void loop() {
        double now = timer.seconds();
        double step = SPEED_DEG_S * Math.min(now - lastTime, 0.05);
        lastTime = now;
        if (stage < STAGES.length) {
            if (gamepad1.b) {
                status = "已中止，保持当前指令";
                stage = STAGES.length;
            } else if (now >= holdUntil) {
                double target = stage == 1 ? right : left;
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
