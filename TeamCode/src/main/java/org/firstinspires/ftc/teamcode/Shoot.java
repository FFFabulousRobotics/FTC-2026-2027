package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;

@Configurable
public class Shoot {
    public static double distance;
    private double targetVelocity, currentVelocity;

    private final Pinpoint pinpoint = new Pinpoint();
    private DcMotorEx flywheel;

    private boolean MOVING_SHOOT;

    //extend from last year
    public static double MOVING_SHOOT_LEAD_TIME_SEC = 3.0;
    public static double MOVING_SHOOT_MAX_LEAD_IN = 36.0;

    public void setShootMode(boolean MOVING_SHOOT) {
        this.MOVING_SHOOT = MOVING_SHOOT;
    }

    public void init(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setVelocityPIDFCoefficients(0.0092, 0, 0, 0.0002);//extend from last year
        flywheel.setPower(0.0);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public static double distance() {
        double CurrentX = Pinpoint.pp.getPosX(DistanceUnit.INCH);
        double CurrentY = Pinpoint.pp.getPosY(DistanceUnit.INCH);
        double TargetX, TargetY;
        if(CurrentX > Position.MIDDLE) {
            TargetX = Position.SHOOT_POSE_2.getX();
            TargetY = Position.SHOOT_POSE_2.getY();
        }
        else {
            TargetX = Position.SHOOT_POSE_1.getX();
            TargetY = Position.SHOOT_POSE_1.getY();
        }

        double ErrorX = CurrentX - TargetX;
        double ErrorY = CurrentY - TargetY;

        distance = Math.sqrt(Math.pow(ErrorX, 2) + Math.pow(ErrorY, 2));
        return distance;
    }

    private void velocity() {
        double ShootDistance = distance;

        if(MOVING_SHOOT) {
            double x = Pinpoint.pp.getPosX(DistanceUnit.INCH);
            double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);

            Pose goal = x > Position.MIDDLE
                    ? Position.SHOOT_POSE_2
                    : Position.SHOOT_POSE_1;

            double dx = goal.getX() - x;
            double dy = goal.getY() - y;

            double vx = Pinpoint.pp.getVelX(DistanceUnit.INCH);
            double vy = Pinpoint.pp.getVelY(DistanceUnit.INCH);

            if(Math.hypot(vx, vy) >= 3.0) {
                double leadX = vx * MOVING_SHOOT_LEAD_TIME_SEC;
                double leadY = vy * MOVING_SHOOT_LEAD_TIME_SEC;

                double leadLength = Math.hypot(leadX, leadY);
                if(leadLength > MOVING_SHOOT_MAX_LEAD_IN) {
                    double scale = MOVING_SHOOT_MAX_LEAD_IN / leadLength;
                    leadX *= scale;
                    leadY *= scale;
                }

                ShootDistance = Math.hypot(goal.getX() - x -leadX, goal.getY() - y - leadY);
            }

        }

        targetVelocity = Range.clip(ShootDistance, 0, 1900);//need tuning
        flywheel.setVelocity(targetVelocity);
    }

    public double update() {
        distance();
        velocity();
        currentVelocity = flywheel.getVelocity();
        return currentVelocity;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public void stop() {
        if (flywheel != null) {
            flywheel.setPower(0.0);
            flywheel.setMotorDisable();
        }
    }
}
