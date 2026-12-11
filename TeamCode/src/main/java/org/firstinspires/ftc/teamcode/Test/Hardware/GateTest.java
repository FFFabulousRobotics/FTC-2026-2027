package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Gate;

@TeleOp(name = "Gate Test", group = "Test")
public class GateTest extends OpMode {

    Gate gate = new Gate();

    @Override
    public void init() {
        gate.init(hardwareMap);
    }

    @Override
    public void loop() {
        if(gamepad1.aWasPressed()) gate.toggle();

        telemetry.addData("State", gate.state());
        telemetry.addData("Position", gate.position());
        telemetry.update();
    }
}
