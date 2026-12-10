package org.firstinspires.ftc.teamcode.ManualOpMode.Static;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.ManualOpMode.Formal.ManualOpModeRobotCentric;

/** 无头驾驶；飞轮和背板人工设置，云台舵机锁定 0.5。 */
@TeleOp(name = "Static Manual", group = "Manual")
public class StaticManualFieldCentric extends ManualOpModeRobotCentric {
    private static final double MAX_VELOCITY = 1900.0;
    private static final double VELOCITY_STEP = 20.0, BOARD_STEP = 0.2;
    private DcMotorEx flywheel;
    private double flywheelVelocity = 1500.0;
    private double boardPosition;

    @Override protected boolean isFieldCentric() { return true; }
    @Override protected boolean usesPositionAiming() { return false; }
    @Override protected String turretControlHint() {
        return "云台固定 0.5 / 0.5；背板不初始化；↑/↓ 转速 ±20，→/← 背板 ±0.2";
    }

    @Override protected void initShooter() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret.initLocked(hardwareMap);
        double previousPosition = board.getPosition();
        // 未知命令时仅设定首个按键的计算基准；这里不向背板下发位置。
        boardPosition = Double.isFinite(previousPosition) && previousPosition >= 0 && previousPosition <= 1
                ? previousPosition : 0.399;
    }

    @Override protected void showShooterSettings() {
        telemetry.addData("Static target / board", "%.0f ticks/s / %.3f", flywheelVelocity, boardPosition);
    }

    @Override protected void updateShooter() {
        int velocitySteps = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        int boardSteps = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        flywheelVelocity = Range.clip(flywheelVelocity + VELOCITY_STEP * velocitySteps, 0, MAX_VELOCITY);
        if (boardSteps != 0) {
            boardPosition = Range.clip(boardPosition + BOARD_STEP * boardSteps, 0, 1);
            board.setPosition(boardPosition);
            board.setPwmEnable();
        }
        turret.holdServoCenter();
        flywheel.setVelocity(flywheelVelocity);
        if (flywheelVelocity <= 0) flywheel.setPower(0);
        telemetry.addData("Flywheel measured (ticks/s)", flywheel.getVelocity());
    }

    @Override protected void stopShooter() {
        if (flywheel != null) {
            flywheel.setVelocity(0);
            flywheel.setPower(0);
        }
    }
}
