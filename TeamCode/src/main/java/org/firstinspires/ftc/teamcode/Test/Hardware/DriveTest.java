package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Drive;

@TeleOp(name = "Drive Test", group = "Test")
public class DriveTest extends OpMode {

    Drive drive = new Drive();

    @Override
    public void init() {
        drive.init(hardwareMap);
    }

    @Override
    public void loop() {
        drive.update(gamepad1);

        telemetry.addData("Forward", "%.2f", -gamepad1.left_stick_y);
        telemetry.addData("Strafe", "%.2f", gamepad1.left_stick_x);
        telemetry.addData("Rotate", "%.2f", gamepad1.right_stick_x);
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
