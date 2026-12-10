package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Shoot Velocity Test", group = "Test")
public class ShootVelocityTest extends OpMode {
    private static final double TARGET_VELOCITY = 1900.0;
    private DcMotorEx flywheel;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setPower(0);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry.addLine("单电机 flywheel：按 START 后固定 1900 ticks/s");
        telemetry.update();
    }

    @Override
    public void start() {
        flywheel.setVelocity(TARGET_VELOCITY);
    }

    @Override
    public void loop() {
        flywheel.setVelocity(TARGET_VELOCITY);
        double velocity = flywheel.getVelocity();
        telemetry.addData("target (ticks/s)", TARGET_VELOCITY);
        telemetry.addData("velocity (ticks/s)", "%.1f", velocity);
        telemetry.addData("error (ticks/s)", "%.1f", TARGET_VELOCITY - velocity);
        telemetry.addData("power", "%.3f", flywheel.getPower());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (flywheel != null) {
            flywheel.setVelocity(0);
            flywheel.setPower(0);
        }
    }
}
