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
        update(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, 1.0);
    }

    public void update(double forward, double strafe, double rotate, double power) {
        double scale = power / Math.max(1.0,
                Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate));

        motor[0].setPower((forward + strafe + rotate) * scale);
        motor[1].setPower((forward - strafe - rotate) * scale);
        motor[2].setPower((forward - strafe + rotate) * scale);
        motor[3].setPower((forward + strafe - rotate) * scale);
    }

    public void stop() {
        for(int i = 0; i <= 3; i++) {
            motor[i].setPower(0.0);
        }
    }
}
