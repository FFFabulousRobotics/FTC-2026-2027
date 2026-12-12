package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@Configurable
@TeleOp(name = "Shoot Velocity Test", group = "Test")
public class ShootVelocityTest extends OpMode {
    public static double P = 0.0092;
    public static double F = 0.00020;
    private static final double TARGET = 1000;
    private DcMotorEx flywheel;

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setPower(0);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        double measuredSpeed = Math.abs(flywheel.getVelocity());
        double error = TARGET - measuredSpeed;
        double feedforward = F * TARGET;
        double proportional = P * error;
        double rawPower = feedforward + proportional;
        double outputPower = Range.clip(rawPower, 0.0, 1.0);
        flywheel.setPower(outputPower);

        telemetry.addData("Target / actual (ticks/s)", "%.0f / %.1f", TARGET, measuredSpeed);
        telemetry.addData("Power", "%.3f", outputPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.setPower(0);
    }
}
