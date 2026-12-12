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
    public static double P = 0.0184;
    public static double F = 0.00040;
    public static double distance;
    private double targetVelocity;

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
        flywheel.setPower(0.0);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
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

    public static double flywheelPower(double target, double measured, double p, double f) {
        return Range.clip(f * target + p * (target - measured), 0.0, 1.0);
    }

    public double update() {
        distance();
        velocity();
        return updateFixed(targetVelocity);
    }

    public double updateFixed(double ticksPerSecond) {
        targetVelocity = ticksPerSecond;
        double currentVelocity = Math.abs(flywheel.getVelocity());
        flywheel.setPower(flywheelPower(targetVelocity, currentVelocity, P, F));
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
