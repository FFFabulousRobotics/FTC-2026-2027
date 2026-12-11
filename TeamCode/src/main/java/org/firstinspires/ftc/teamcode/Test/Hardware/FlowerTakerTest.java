package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FlowerTaker;

@TeleOp(name = "FlowerTaker Test", group = "Test")
public class FlowerTakerTest extends OpMode {

    FlowerTaker flowerTaker = new FlowerTaker();

    @Override
    public void init() {
        flowerTaker.init(hardwareMap);
    }

    @Override
    public void loop() {
        if(gamepad1.xWasPressed()) flowerTaker.toggle();
        flowerTaker.update();

        telemetry.addData("State", flowerTaker.state());
        telemetry.addData("Position", flowerTaker.position());
        telemetry.update();
    }

    @Override
    public void stop() {
        flowerTaker.closetheTaker();
    }
}
