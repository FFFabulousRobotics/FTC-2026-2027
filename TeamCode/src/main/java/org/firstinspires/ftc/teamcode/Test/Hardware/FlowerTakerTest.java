package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "FlowerTaker Test", group = "Test")
public class FlowerTakerTest extends OpMode {

    private Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean lowered, vibrate;

    private static final double OFF_POSITION = 0.5;
    private static final double ON_POSITION = 0.2;
    private static final double VIBRATE_POSITION = 0.22;
    private static final double VIBRATE_INTERVAL = 0.4;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "flowertaker");
        lowered = vibrate = false;
        servo.setPosition(OFF_POSITION);
        telemetry.addLine("A：放下并持续震荡；B：收起");
    }

    @Override
    public void loop() {
        boolean openPressed = gamepad1.aWasPressed();
        boolean closePressed = gamepad1.bWasPressed();
        if (closePressed) {
            lowered = vibrate = false;
            servo.setPosition(OFF_POSITION);
        } else if (openPressed) {
            lowered = true;
            vibrate = false;
            servo.setPosition(ON_POSITION);
            timer.reset();
        }

        if (lowered && timer.seconds() >= VIBRATE_INTERVAL) {
            vibrate = !vibrate;
            servo.setPosition(vibrate ? VIBRATE_POSITION : ON_POSITION);
            timer.reset();
        }

        telemetry.addLine("A：放下并持续震荡；B：收起");
        telemetry.addData("State", lowered ? "放下 / 震荡中" : "收起");
        telemetry.addData("CurrentPosition", servo.getPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        servo.setPosition(OFF_POSITION);
    }
}
