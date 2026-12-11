package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Gate {
    private Servo gate;

    private double GATE_CLOSE = 0.0;
    private double GATE_OPEN = 0.3;
    private boolean GATE_STATE = false;

    public void init(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(GATE_CLOSE);
        GATE_STATE = false;
    }

    public void update() {
        gate.setPosition(GATE_STATE ? GATE_CLOSE : GATE_OPEN);
        GATE_STATE = !GATE_STATE;
    }
}
