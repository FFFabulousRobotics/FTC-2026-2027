package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.Board;

@Configurable
@TeleOp(name = "Board Test", group = "Test")
public class BoardTest extends OpMode {
    public static double INITIAL_POSITION = Board.BOARD_INIT_POSITION;
    private static final double POSITION_STEP = 0.01;
    private Servo board;
    private double position;

    @Override
    public void init() {
        board = hardwareMap.get(Servo.class, "board");
        board.setDirection(Servo.Direction.FORWARD);
        position = Board.clipPosition(INITIAL_POSITION);
        board.setPosition(position);
        showTelemetry();
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) position += POSITION_STEP;
        if (gamepad1.aWasPressed()) position -= POSITION_STEP;
        position = Board.clipPosition(position);
        board.setPosition(position);
        showTelemetry();
    }

    private void showTelemetry() {
        telemetry.addLine("Y（上）位置 +0.01，A（下）位置 -0.01，松开保持");
        telemetry.addData("Board command", "%.3f (%.2f ~ %.2f)", position,
                Board.BOARD_MIN_POSITION, Board.BOARD_INIT_POSITION);
        telemetry.addData("Current Position", board.getPosition());
        telemetry.update();
    }
}
