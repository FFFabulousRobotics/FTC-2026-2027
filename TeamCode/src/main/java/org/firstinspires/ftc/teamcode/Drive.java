package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Drive {
    private DcMotor[] motor = new DcMotor[4];
    private double lf = 1.0873, rf = 1.0503, lb = 0.9356, rb = 0.9268;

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

    public void setFactors(double lf, double rf, double lb, double rb) {
        this.lf = lf;
        this.rf = rf;
        this.lb = lb;
        this.rb = rb;
    }

    public void update(double forward, double strafe, double rotate, double power) {
        double frontLeft = (forward + strafe + rotate) * lf;
        double frontRight = (forward - strafe - rotate) * rf;
        double backLeft = (forward - strafe + rotate) * lb;
        double backRight = (forward + strafe - rotate) * rb;
        double max = Math.max(Math.max(Math.abs(frontLeft), Math.abs(frontRight)),
                Math.max(Math.abs(backLeft), Math.abs(backRight)));
        double scale = power / Math.max(1.0, max);

        motor[0].setPower(frontLeft * scale);
        motor[1].setPower(frontRight * scale);
        motor[2].setPower(backLeft * scale);
        motor[3].setPower(backRight * scale);
    }

    public void stop() {
        for(int i = 0; i <= 3; i++) {
            motor[i].setPower(0.0);
        }
    }
}
