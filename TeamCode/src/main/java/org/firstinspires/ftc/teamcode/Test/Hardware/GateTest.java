package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "Gate Test", group = "Test")
public class GateTest extends OpMode {
    private static final double CLOSED_POSITION = 0.0;
    private static final double OPEN_POSITION = 0.3;
    private ServoImplEx gate;
    private double position;

    @Override
    public void init() {
        gate = hardwareMap.get(ServoImplEx.class, "gate");
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gate.setDirection(Servo.Direction.FORWARD);
        position = CLOSED_POSITION;
        updateGate();
    }

    @Override
    public void loop() {
        if (gamepad1.xWasPressed()) {
            position = position == OPEN_POSITION
                    ? CLOSED_POSITION : OPEN_POSITION;
        }
        if (gamepad1.aWasPressed()) position = CLOSED_POSITION;
        if (gamepad1.bWasPressed()) position = OPEN_POSITION;
        updateGate();
    }

    private void updateGate() {
        gate.setPosition(position);
        telemetry.addLine("X 切换开闸 / 关闸");
        telemetry.addLine("A 关闸 0.0，B 开闸 0.3，松开保持");
        telemetry.addData("Gate", position == OPEN_POSITION ? "OPEN"
                : position == CLOSED_POSITION ? "CLOSED" : "TEST POSITION");
        telemetry.addData("Gate command", gate.getPosition());
        telemetry.update();
    }
}
