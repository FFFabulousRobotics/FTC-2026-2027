package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Gate {
    private Servo gate;

    private double GATE_CLOSE = 0.0;
    private double GATE_OPEN = 0.3;
    public boolean GATE_STATE = false;

    public void init(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(GATE_CLOSE);
        GATE_STATE = false;
    }

    public void open() {
        gate.setPosition(GATE_OPEN);
        GATE_STATE = true;
    }

    public void close() {
        gate.setPosition(GATE_CLOSE);
        GATE_STATE = false;
    }

    public void toggle() {
        gate.setPosition(GATE_STATE ? GATE_CLOSE : GATE_OPEN);
        GATE_STATE = !GATE_STATE;
    }

    public String state() {
        return GATE_STATE ? "true" : "false";
    }

    public double position() {
        return gate.getPosition();
    }
}
