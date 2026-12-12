package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class FlowerTaker {
    private Servo flowerTaker;
    private ElapsedTime timer = new ElapsedTime();

    private double OFF_POSITION = 0.6;
    private double ON_POSITION = 0.25;
    private double VIBRATE_POSITION = 0.28;
    private double VIBRATE_TIME = 0.4;
    private boolean TAKER_STATE = false;
    private boolean VIBRATE = false;

    public void init(HardwareMap hardwareMap) {
        flowerTaker = hardwareMap.get(Servo.class, "flowertaker");
        flowerTaker.setPosition(OFF_POSITION);
        TAKER_STATE = VIBRATE = false;
    }
    public void closetheTaker() {
        flowerTaker.setPosition(OFF_POSITION);
        TAKER_STATE = false;
        VIBRATE = false;
    }

    public void opentheTaker() {
        flowerTaker.setPosition(ON_POSITION);
        TAKER_STATE = true;
        VIBRATE = false;
        timer.reset();
    }

    public void update() {
        if(TAKER_STATE && timer.seconds() >= VIBRATE_TIME) {//need tuning
            VIBRATE = !VIBRATE;
            flowerTaker.setPosition(VIBRATE ? VIBRATE_POSITION : ON_POSITION);
            timer.reset();
        }
    }

    public void toggle() {
        if(TAKER_STATE) closetheTaker();
        else opentheTaker();
    }

    public String state() {
        return TAKER_STATE ? "true" : "false";
    }

    public double position() {
        return flowerTaker.getPosition();
    }
}
