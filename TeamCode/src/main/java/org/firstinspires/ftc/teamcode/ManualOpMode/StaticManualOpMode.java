package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Static Manual", group = "Manual")
public class StaticManualOpMode extends ManualOpMode {

    @Override
    protected void initShooter() {
        Servo left = hardwareMap.get(Servo.class, "leftturret");
        Servo right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        double center = 0.5 + Turret.TURRET_SERVO_OFFSET;
        left.setPosition(center + Turret.TURRET_SERVO_INTERLOCK_OFFSET);
        right.setPosition(center - Turret.TURRET_SERVO_INTERLOCK_OFFSET);
    }

    @Override
    protected double updateShooter() {
        Shoot.distance();
        return shoot.updateFixed(1500);
    }
}
