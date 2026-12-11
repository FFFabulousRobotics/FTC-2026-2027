package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Intake;

@TeleOp(name = "Intake Test", group = "Test")
public class IntakeTest extends OpMode {

    Intake intake = new Intake();

    @Override
    public void init() {
        intake.init(hardwareMap);
    }

    @Override
    public void loop() {
        if(gamepad1.x) intake.intake();
        else if(gamepad1.y) intake.kick();
        else intake.stop();

        telemetry.addData("State", gamepad1.x ? "Intake" : gamepad1.y ? "Kick" : "Stop");
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
    }
}
