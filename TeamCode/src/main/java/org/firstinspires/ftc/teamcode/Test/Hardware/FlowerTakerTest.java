package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "FlowerTaker Test", group = "Test")
public class FlowerTakerTest extends OpMode {

    Servo servo;


    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "flowertaker");
        servo.setPosition(0.5);
    }

    public void loop() {
        servo.setPosition(0.0);

        telemetry.addData("CurrentPosition", servo.getPosition());
        telemetry.update();
    }
}
