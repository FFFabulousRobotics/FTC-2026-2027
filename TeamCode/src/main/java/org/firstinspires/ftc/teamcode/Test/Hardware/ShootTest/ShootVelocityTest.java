package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shoot;

@Configurable
@TeleOp(name = "Shoot Velocity Test", group = "Test")
public class ShootVelocityTest extends OpMode {
    private static double TARGET = 1500;
    private final Shoot shoot = new Shoot();

    Intake intake = new Intake();

    @Override
    public void init() {
        shoot.init(hardwareMap);

        intake.init(hardwareMap);
    }

    @Override
    public void loop() {
        intake.feed();
        double measuredSpeed = shoot.updateFixed(TARGET);
        telemetry.addData("Target / actual (ticks/s)", "%.0f / %.1f", TARGET, measuredSpeed);
        telemetry.update();
    }

    @Override
    public void stop() {
        shoot.stop();
    }
}
