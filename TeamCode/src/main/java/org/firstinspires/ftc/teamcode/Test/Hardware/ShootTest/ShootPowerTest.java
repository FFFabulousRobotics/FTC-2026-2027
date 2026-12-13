package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shoot;

@Configurable
@TeleOp(name = "Shoot Power Test", group = "Test")
public class ShootPowerTest extends OpMode {
    DcMotorEx flywheel;

    Intake intake = new Intake();

    @Override
    public void init() {
        flywheel = Shoot.initFlywheel(hardwareMap, DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.init(hardwareMap);
    }

    @Override
    public void loop() {
        intake.feed();

        flywheel.setPower(1.0);

        telemetry.addData("velocity", flywheel.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.setPower(0.0);
    }
}
