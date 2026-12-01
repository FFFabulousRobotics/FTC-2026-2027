package org.firstinspires.ftc.teamcode.Test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shoot;

/** 仅吸取和发射：按送球时间线性增加目标 ticks/s，不接底盘、PP、云台、背板。 */
@Configurable
@TeleOp(name = "Shoot Compensation Test", group = "Test")
public class ShootCompensationTest extends OpMode {
    public static double BASE_VELOCITY_TICKS_S = 1500.0;
    public static double MAX_COMPENSATION_TICKS_S = 60.0;
    public static double SPINUP_TIME_S = 3.0;
    public static double GATE_DELAY_S = 0.20;
    public static double FEED_TIME_S = 0.35;
    public static double CLEARANCE_TIME_S = 0.25;

    private enum Phase { IDLE, SPINUP, GATE_DELAY, FEEDING, CLEARANCE }
    private final Shoot shoot = new Shoot();
    private final Intake intake = new Intake();
    private final ElapsedTime timer = new ElapsedTime();
    private ServoImplEx gate;
    private Phase phase = Phase.IDLE;
    private boolean enabled;
    private double shotBase, shotCompensation, shotSpinup, shotGateDelay, shotFeedTime, shotClearance;
    private double targetVelocity, compensation, progress;

    @Override
    public void init() {
        shoot.initFlywheels(hardwareMap);
        intake.init(hardwareMap);
        gate = hardwareMap.get(ServoImplEx.class, "gate");
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        closeGate();
        enabled = false;
        showTelemetry();
    }

    @Override
    public void init_loop() {
        showTelemetry();
    }

    @Override
    public void loop() {
        if (gamepad1.b) {
            enabled = false;
            cancelShot();
            targetVelocity = compensation = progress = 0;
            shoot.setVelocity(0);
            showTelemetry();
            return;
        }

        if (phase == Phase.IDLE) {
            BASE_VELOCITY_TICKS_S = Range.clip(BASE_VELOCITY_TICKS_S
                    + 20 * ((gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0)),
                    0, Shoot.MAX_TARGET_VELOCITY_TICKS_S);
            MAX_COMPENSATION_TICKS_S = Range.clip(MAX_COMPENSATION_TICKS_S
                    + 10 * ((gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0)),
                    0, Shoot.MAX_TARGET_VELOCITY_TICKS_S - BASE_VELOCITY_TICKS_S);
            FEED_TIME_S = Range.clip(FEED_TIME_S
                    + 0.05 * ((gamepad1.yWasPressed() ? 1 : 0) - (gamepad1.aWasPressed() ? 1 : 0)), 0.05, 3.0);
        }
        if (gamepad1.xWasPressed()) {
            enabled = !enabled;
            if (!enabled) cancelShot();
        }

        if (gamepad1.left_bumper) {
            cancelShot();
            intake.kick();
            compensation = progress = 0;
            targetVelocity = enabled ? Range.clip(BASE_VELOCITY_TICKS_S, 0, Shoot.MAX_TARGET_VELOCITY_TICKS_S) : 0;
            shoot.setVelocity(targetVelocity);
            showTelemetry();
            return;
        }
        if (gamepad1.rightTriggerWasPressed() && phase == Phase.IDLE) beginShot();

        switch (phase) {
            case SPINUP:
                if (timer.seconds() >= shotSpinup) nextPhase(Phase.GATE_DELAY);
                break;
            case GATE_DELAY:
                if (timer.seconds() >= shotGateDelay) nextPhase(Phase.FEEDING);
                break;
            case FEEDING:
                if (timer.seconds() >= shotFeedTime) nextPhase(Phase.CLEARANCE);
                break;
            case CLEARANCE:
                if (timer.seconds() >= shotClearance) nextPhase(Phase.IDLE);
                break;
            case IDLE:
                break;
        }

        progress = phase == Phase.FEEDING ? Range.clip(timer.seconds() / shotFeedTime, 0, 1)
                : (phase == Phase.CLEARANCE ? 1.0 : 0.0);
        compensation = phase == Phase.FEEDING || phase == Phase.CLEARANCE ? shotCompensation * progress : 0;
        double base = phase == Phase.IDLE ? BASE_VELOCITY_TICKS_S : shotBase;
        targetVelocity = enabled ? Range.clip(base + compensation, 0, Shoot.MAX_TARGET_VELOCITY_TICKS_S) : 0;
        shoot.setVelocity(targetVelocity);

        if (phase == Phase.GATE_DELAY || phase == Phase.FEEDING) gate.setPosition(Shoot.GATE_OPEN_POSITION);
        else closeGate();
        if (phase == Phase.FEEDING) intake.feed();
        else if (phase == Phase.IDLE && gamepad1.left_trigger_pressed) intake.intake();
        else intake.stop();
        showTelemetry();
    }

    private void beginShot() {
        // 每组开始锁定一份参数，保证一次四球送球窗口中的目标曲线连续。
        shotBase = Range.clip(BASE_VELOCITY_TICKS_S, 0, Shoot.MAX_TARGET_VELOCITY_TICKS_S);
        shotCompensation = Range.clip(MAX_COMPENSATION_TICKS_S, 0, Shoot.MAX_TARGET_VELOCITY_TICKS_S - shotBase);
        shotSpinup = Math.max(0, SPINUP_TIME_S);
        shotGateDelay = Math.max(0, GATE_DELAY_S);
        shotFeedTime = Range.clip(FEED_TIME_S, 0.05, 3.0);
        shotClearance = Math.max(0, CLEARANCE_TIME_S);
        enabled = true;
        intake.stop();
        closeGate();
        nextPhase(Phase.SPINUP);
    }

    private void nextPhase(Phase next) {
        phase = next;
        timer.reset();
    }

    private void cancelShot() {
        phase = Phase.IDLE;
        intake.stop();
        closeGate();
    }

    private void closeGate() {
        gate.setPosition(Shoot.GATE_CLOSED_POSITION);
    }

    private void showTelemetry() {
        telemetry.addLine("L2 吸取；L1 吐球/取消本组；R2 开始一组；X 飞轮开关；B 全停");
        telemetry.addLine("↑/↓ 基准 ±20 ticks/s；→/← 补偿 ±10 ticks/s；Y/A 送球时间 ±0.05s（空闲时）");
        telemetry.addData("phase", phase);
        telemetry.addData("flywheel", enabled ? "ON" : "OFF");
        telemetry.addData("base / max compensation", "%.0f / +%.0f ticks/s", BASE_VELOCITY_TICKS_S, MAX_COMPENSATION_TICKS_S);
        telemetry.addData("feed time", "%.2f s | spinup %.2f s", FEED_TIME_S, SPINUP_TIME_S);
        telemetry.addData("ramp", "%.0f%% | +%.1f ticks/s", progress * 100, compensation);
        telemetry.addData("target / measured", "%.1f / %.1f ticks/s", targetVelocity, shoot.getMeasuredVelocity());
        telemetry.addData("flywheel power", "%.3f", shoot.getPower());
        telemetry.addLine("按整组送球时间补偿，没有逐球检测；装四球后观察轨迹和最低实际转速");
        telemetry.update();
    }

    @Override
    public void stop() {
        enabled = false;
        intake.stop();
        shoot.setVelocity(0);
        closeGate();
    }
}
