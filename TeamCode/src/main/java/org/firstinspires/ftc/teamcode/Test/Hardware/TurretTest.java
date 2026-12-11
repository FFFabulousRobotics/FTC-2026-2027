package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends OpMode {

    Pinpoint pinpoint = new Pinpoint();
    Turret turret = new Turret();

    @Override
    public void init() {
        pinpoint.init(hardwareMap);
        turret.init(hardwareMap);
    }

    @Override
    public void loop() {
        pinpoint.update();
        Turret.AimResult aim = turret.update();

        telemetry.addData("State", Pinpoint.pp.getDeviceStatus());
        telemetry.addData("Has target", aim.hasTarget);
        telemetry.addData("Angle", aim.turretAngleDeg);
        telemetry.addData("Position", turret.getLastServoPosition());
        telemetry.update();
    }
}
