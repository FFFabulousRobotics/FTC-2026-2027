package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;

@Configurable
public class Shoot {
    public static final double STATIC_VELOCITY = 1480;

    // 按距离递增排列。每行是一组实测值，背板和飞轮共用同一组距离节点。
    //    距离 (in)   Board   飞轮 (ticks/s)
    private static final double[][] SHOT_TABLE = {
            {20.21,  0.685,  1380},
            {29.95,  0.790,  1420},
            {35.19,  0.850,  1400},
            {40.54,  0.875,  1440},
            {46.91,  Board.STATIC_POSITION,  STATIC_VELOCITY},
            {50.01,  0.940,  1500},
            {55.19,  0.940,  1500},
            {66.36,  0.935,  1540},
            {87.53,  0.940,  1620}
    };
    private static final int BOARD_POSITION = 1;
    private static final int FLYWHEEL_VELOCITY = 2;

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
        if (mode == DcMotor.RunMode.RUN_USING_ENCODER) {
            flywheel.setVelocityPIDFCoefficients(602.9128, 0, 0, 13.1068);
        }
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

    // 分段线性插值，超出实测范围时沿用最近的端点。
    private static double interpolate(double inches, int column) {
        if (!Double.isFinite(inches)) return Double.NaN;
        if (inches <= SHOT_TABLE[0][0]) return SHOT_TABLE[0][column];
        for (int i = 1; i < SHOT_TABLE.length; i++) {
            double[] upper = SHOT_TABLE[i];
            if (inches <= upper[0]) {
                double[] lower = SHOT_TABLE[i - 1];
                double t = (inches - lower[0]) / (upper[0] - lower[0]);
                return lower[column] + t * (upper[column] - lower[column]);
            }
        }
        return SHOT_TABLE[SHOT_TABLE.length - 1][column];
    }

    static double boardPositionAt(double inches) {
        return interpolate(inches, BOARD_POSITION);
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

        if (!Double.isFinite(ShootDistance)) {
            targetVelocity = 0;
            return;
        }

        targetVelocity = interpolate(ShootDistance, FLYWHEEL_VELOCITY);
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
