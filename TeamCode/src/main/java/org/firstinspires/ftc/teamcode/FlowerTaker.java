package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class FlowerTaker {
    private Servo flowerTaker;
    private ElapsedTime timer = new ElapsedTime();
    private double preTime;

    private double OFF_POSITION = 0.5;
    private double ON_POSITION = 0.2;
    private double VIBRATE_POSITION = 0.22;
    private boolean TAKER_STATE = false;
    private boolean VIBRATE = false;

    public void init(HardwareMap hardwareMap) {
        flowerTaker = hardwareMap.get(Servo.class, "flowertaker");
        flowerTaker.setPosition(OFF_POSITION);
    }
    public void closetheTaker() {
        flowerTaker.setPosition(OFF_POSITION);
        TAKER_STATE = false;
    }

    public void opentheTaker() {
        flowerTaker.setPosition(ON_POSITION);
        TAKER_STATE = true;
        VIBRATE = false;
        timer.reset();
    }

    public void update() {
        if(TAKER_STATE) {
            if(timer.seconds() - preTime > 0.4) {//need tuning
                flowerTaker.setPosition(VIBRATE ? VIBRATE_POSITION : ON_POSITION);
                VIBRATE = !VIBRATE;
            }
        }
        preTime = timer.seconds();
    }
}
