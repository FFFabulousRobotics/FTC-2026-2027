package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Drive {
    private DcMotor[] motor = new DcMotor[4];

    public void init(HardwareMap hardwareMap) {
        motor[0] = hardwareMap.get(DcMotor.class, "lf");
        motor[1] = hardwareMap.get(DcMotor.class, "rf");
        motor[2] = hardwareMap.get(DcMotor.class, "lb");
        motor[3] = hardwareMap.get(DcMotor.class, "rb");

        for(int i = 0; i <= 3; i++) {
            motor[i].setPower(0.0);
            motor[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor[i].setDirection(i == 0 || i == 3 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
    }

    public void update(Gamepad gamepad1) {
        double forword = -gamepad1.left_stick_y;
        double strate = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        double scale = Math.max(1.0,
                Math.abs(forword) + Math.abs(strate) + Math.abs(rotate));

        motor[0].setPower((forword + strate + rotate) / scale);
        motor[1].setPower((forword - strate - rotate) / scale);
        motor[2].setPower((forword - strate + rotate) / scale);
        motor[3].setPower((forword + strate - rotate) / scale);
    }

    public void stop() {
        for(int i = 0; i <= 3; i++) {
            motor[i].setPower(0.0);
        }
    }
}
