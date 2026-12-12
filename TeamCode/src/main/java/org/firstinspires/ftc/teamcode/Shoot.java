package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;

@Configurable
public class Shoot {
    public static double distance;
    private double targetVelocity;

    private DcMotorEx flywheel;

    private boolean MOVING_SHOOT;

    //extend from last year
    public static double MOVING_SHOOT_LEAD_TIME_SEC = 3.0;
    public static double MOVING_SHOOT_MAX_LEAD_IN = 36.0;

    public void setShootMode(boolean MOVING_SHOOT) {
        this.MOVING_SHOOT = MOVING_SHOOT;
    }

    public void init(HardwareMap hardwareMap) {
        flywheel = initFlywheel(hardwareMap);
    }

    public static DcMotorEx initFlywheel(HardwareMap hardwareMap) {
        return initFlywheel(hardwareMap, DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public static DcMotorEx initFlywheel(HardwareMap hardwareMap, DcMotor.RunMode mode) {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setPower(0.0);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(mode);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return flywheel;
    }

    public static double distance() {
        double x = Pinpoint.pp.getPosX(DistanceUnit.INCH);
        double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);
        Pose goal = Position.getShootTarget(y);
        distance = Math.hypot(goal.getX() - x, goal.getY() - y);
        return distance;
    }

    private void velocity() {
        double ShootDistance = distance;

        if(MOVING_SHOOT) {
            double x = Pinpoint.pp.getPosX(DistanceUnit.INCH);
            double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);

            Pose goal = Position.getShootTarget(y);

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

                ShootDistance = Math.hypot(dx - leadX, dy - leadY);
            }

        }

        targetVelocity = Range.clip(ShootDistance, 0, 1900);//need tuning
    }

    public double update() {
        distance();
        velocity();
        return updateFixed(targetVelocity);
    }

    public double updateFixed(double ticksPerSecond) {
        targetVelocity = ticksPerSecond;
        flywheel.setVelocity(targetVelocity);
        return flywheel.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public void stop() {
        if (flywheel != null) {
            flywheel.setVelocity(0);
            flywheel.setMotorDisable();
        }
    }
}
