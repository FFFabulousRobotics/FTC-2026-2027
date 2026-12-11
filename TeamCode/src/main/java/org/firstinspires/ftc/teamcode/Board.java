package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Board {
    private Servo board;

    private double BOARD_MAX_POSITION = 0.2;//need tuning

    public void init(HardwareMap hardwareMap) {
        board = hardwareMap.get(Servo.class, "board");
        board.setPosition(0.0);
    }

    public void update() {
        double BoardDistance = Shoot.distance();

        // 距离 -> 背板位置，待拟合。
    }
}
