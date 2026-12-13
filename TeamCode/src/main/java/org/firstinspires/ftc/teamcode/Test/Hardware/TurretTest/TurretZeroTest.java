package org.firstinspires.ftc.teamcode.Test.Hardware.TurretTest;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Turret Zero Test", group = "Test")
public class TurretZeroTest extends OpMode {

    private Servo leftturret, rightturret;
    private double offset;

    @Override
    public void init() {
        leftturret = hardwareMap.get(Servo.class, "leftturret");
        rightturret = hardwareMap.get(Servo.class, "rightturret");
        leftturret.setDirection(Servo.Direction.FORWARD);
        rightturret.setDirection(Servo.Direction.FORWARD);
        offset = Turret.TURRET_SERVO_OFFSET;
        setCenter();
    }

    @Override
    public void loop() {
        if(gamepad1.dpadLeftWasPressed()) offset += 0.0005;
        if(gamepad1.dpadRightWasPressed()) offset -= 0.0005;
        if(gamepad1.aWasPressed()) offset = 0;
        setCenter();
    }

    private void setCenter() {
        double preload = Turret.TURRET_SERVO_INTERLOCK_OFFSET;
        double limit = 0.49 - Math.abs(preload);
        offset = Range.clip(offset, -limit, limit);
        double center = 0.5 + offset;
        leftturret.setPosition(center + preload);
        rightturret.setPosition(center - preload);

        telemetry.addLine("D-pad Left +0.0005 / Right -0.0005 / A reset");
        telemetry.addData("TURRET_SERVO_OFFSET", "%.4f", offset);
        telemetry.addData("Center", "%.4f", center);
        telemetry.addData("Left / Right", "%.4f / %.4f", center + preload, center - preload);
        telemetry.update();
    }
}
