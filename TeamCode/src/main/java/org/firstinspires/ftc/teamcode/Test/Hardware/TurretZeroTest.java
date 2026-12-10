package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** 仅将两个云台舵机置于初始中位，不调用自动瞄准或其他机构。 */
@TeleOp(name = "Turret Zero Test", group = "Test")
public class TurretZeroTest extends OpMode {
    @Override
    public void init() {
        ServoImplEx left = hardwareMap.get(ServoImplEx.class, "leftturret");
        ServoImplEx right = hardwareMap.get(ServoImplEx.class, "rightturret");
        for (ServoImplEx servo : new ServoImplEx[]{left, right}) {
            servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
            servo.setDirection(Servo.Direction.FORWARD);
            servo.setPosition(0.5);
            servo.setPwmEnable();
        }
        telemetry.addLine("云台已归初始中位：leftturret = 0.5，rightturret = 0.5");
        telemetry.update();
    }

    @Override
    public void loop() {
    }
}
