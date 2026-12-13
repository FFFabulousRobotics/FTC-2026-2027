package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends OpMode {

    private final Drive drive = new Drive();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Turret turret = new Turret();
    private boolean poseApplied;

    @Override
    public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        turret.init(hardwareMap);
        poseApplied = false;
    }

    private void updatePosition() {
        pinpoint.update();
        if (!poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPose(Position.START_POSE_1);
            poseApplied = true;
            pinpoint.update();
        }
    }

    @Override
    public void init_loop() {
        updatePosition();
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        telemetry.addLine(poseApplied ? "START1 已设置" : "等待 Pinpoint 就绪");
        telemetry.update();
    }

    @Override
    public void loop() {
        updatePosition();
        if (poseApplied) drive.update(gamepad1);
        Turret.AimResult aim = turret.update();

        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        telemetry.addData("X / Y / Heading", "%.2f in / %.2f in / %.1f°",
                Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH),
                Pinpoint.pp.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Has target", aim.hasTarget);
        telemetry.addData("目标角 / 舵机基准位置", "%+.2f° / %.4f",
                aim.targetTurretAngleDeg, turret.getLastServoPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
