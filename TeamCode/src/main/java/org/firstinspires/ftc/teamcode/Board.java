package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

public class Board {
    private Servo board;

    private double BOARD_INIT_POSITION = 1.0;
    private double BOARD_MIN_POSITION = 0.66;
    private double feed = 0.0;

    public void init(HardwareMap hardwareMap) {
        board = hardwareMap.get(Servo.class, "board");
        board.setPosition(BOARD_INIT_POSITION);
        feed = 0.0;
    }

    private double position() {
        double BoardDistance = Shoot.distance();
        // 距离 -> 背板位置，待拟合。

        return 0.0;
    }

    public void update() {

        double position = Range.clip(feed + position(), BOARD_MIN_POSITION, BOARD_INIT_POSITION);
        board.setPosition(position);
    }

    public void feedforward(boolean addsub) {
        feed += addsub ? 0.02 : -0.02;
        feed = Range.clip(feed, -(1 - BOARD_MIN_POSITION), 1 - BOARD_MIN_POSITION);
    }

    public void resetFeed() {
        feed = 0.0;
    }

    public double getFeed() {
        return feed;
    }

    public double getPosition() {
        return board.getPosition();
    }
}
