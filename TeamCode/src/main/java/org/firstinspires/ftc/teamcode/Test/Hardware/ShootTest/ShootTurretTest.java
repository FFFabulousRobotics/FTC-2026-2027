package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Shoot Turret Test", group = "Test")
public class ShootTurretTest extends ShootCurveTest {
    private final Turret turret = new Turret();

    @Override
    public void init() {
        super.init();
        turret.init(hardwareMap);
    }

    @Override
    protected void updateAim() {
        Turret.AimResult aim = turret.update();
        telemetry.addData("云台", aim.hasTarget ? "跟踪中" : "目标不可用，回中");
        telemetry.addData("目标角 / 指令角", "%+.2f° / %+.2f°",
                aim.targetTurretAngleDeg, aim.turretAngleDeg);
    }
}
