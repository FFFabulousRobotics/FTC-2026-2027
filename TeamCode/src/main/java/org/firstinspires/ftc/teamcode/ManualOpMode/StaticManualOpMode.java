package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Shoot;

@TeleOp(name = "Static Manual", group = "Manual")
public class StaticManualOpMode extends ManualOpMode {
    private boolean useCurves;
    private boolean compensateBoard;

    @Override
    protected void initShooter() {
        useCurves = false;
        compensateBoard = false;
        shoot.setShootMode(false);
        board.init(hardwareMap, Board.STATIC_POSITION);

        // Static 直接锁定两只舵机，切换发射模式时不参与自动瞄准。
        Servo left = hardwareMap.get(Servo.class, "leftturret");
        Servo right = hardwareMap.get(Servo.class, "rightturret");
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.FORWARD);
        left.setPosition(0.5);
        right.setPosition(0.5);
    }

    @Override
    protected double updateShooter(double shotSeconds) {
        if (gamepad1.dpadLeftWasPressed()) useCurves = !useCurves;
        if (gamepad1.dpadRightWasPressed()) compensateBoard = !compensateBoard;
        double compensationSeconds = compensateBoard ? shotSeconds : 0.0;
        if (useCurves) {
            double velocity = shoot.update();
            board.update(compensationSeconds);
            return velocity;
        }
        Shoot.distance();
        board.updateFixed(compensationSeconds);
        return shoot.updateFixed(Shoot.STATIC_VELOCITY);
    }

    @Override
    protected void addShooterTelemetry() {
        telemetry.addData("发射模式 (十字键左切换)", useCurves ? "双曲线" : "固定");
        telemetry.addData("背板补偿 (十字键右切换)", compensateBoard ? "开" : "关");
    }
}
