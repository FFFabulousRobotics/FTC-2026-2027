package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Shoot Power Test", group = "Test")
public class ShootPowerTest extends OpMode {
    DcMotorEx flywheel;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setPower(0.0);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        flywheel.setPower(1.0);

        telemetry.addData("velocity", flywheel.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.setPower(0.0);
    }
}
