package org.firstinspires.ftc.teamcode.Auto.Basic;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Shoot;

/** 固定起点 1；loop 直接控制底盘向车身右侧移动，不使用 Pedro 路径。 */
@Configurable
@Autonomous(name = "ShabbyAuto", group = "Auto")
public class ShabbyAuto extends OpMode {
    public static double LEAVE_DISTANCE_IN = 10.0;
    public static double MAX_POWER = 0.25;
    public static double MOVE_TIMEOUT_S = 4.0;
    public static double READY_TIMEOUT_S = 3.0;

    private enum State { WAITING, MOVING, DONE, FAILED }
    private final DcMotor[] motors = new DcMotor[4]; // lf、rf、lb、rb
    private final PinpointLocalization localization = new PinpointLocalization();
    private final Shoot shoot = new Shoot();
    private final ElapsedTime timer = new ElapsedTime();
    private Pose startPose;
    private State state = State.WAITING;
    private String status = "等待开始";
    private boolean poseApplied;
    private double originX, originY, rightX, rightY, movedRight;

    @Override
    public void init() {
        String[] names = {"lf", "rf", "lb", "rb"};
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, names[i]);
            motors[i].setPower(0);
            motors[i].setDirection(i == 0 || i == 3
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        Pose configured = Position.START_POSE_1;
        startPose = configured;
        localization.initAuto(hardwareMap, startPose);
        shoot.initAiming(hardwareMap, false);
        shoot.useGeometricAiming();
    }

    @Override
    public void init_loop() {
        stopDrive();
        localization.update();
        if (localization.isReady()) {
            poseApplied = true;
            shoot.updateAiming(telemetry);
        }
        telemetry.addLine("无需 A/B；START 后直接向车身右侧移动");
        telemetry.addData("Right distance (in)", LEAVE_DISTANCE_IN);
        telemetry.addData("Pinpoint", localization.getDriver().getDeviceStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        state = State.WAITING;
        status = "等待 Pinpoint 就绪";
        timer.reset();
    }

    @Override
    public void loop() {
        Pose2D pose = localization.update();
        if (state == State.WAITING) {
            if (localization.isReady()) {
                localization.getDriver().setPosition(new Pose2D(DistanceUnit.INCH,
                        startPose.getX(), startPose.getY(), AngleUnit.RADIANS, startPose.getHeading()));
                pose = localization.update();
                poseApplied = true;
                originX = pose.getX(DistanceUnit.INCH);
                originY = pose.getY(DistanceUnit.INCH);
                double heading = pose.getHeading(AngleUnit.RADIANS);
                rightX = Math.sin(heading);
                rightY = -Math.cos(heading);
                movedRight = 0;
                timer.reset();
                state = State.MOVING;
                status = "loop 直接右移";
            } else if (timer.seconds() >= READY_TIMEOUT_S) {
                finish(State.FAILED, "PP 未就绪，已停止");
            }
        }
        if (state == State.MOVING) {
            movedRight = (pose.getX(DistanceUnit.INCH) - originX) * rightX
                    + (pose.getY(DistanceUnit.INCH) - originY) * rightY;
            if (!localization.isReady() || !Double.isFinite(movedRight)) {
                finish(State.FAILED, "PP 读数异常，已停止");
            } else if (movedRight >= LEAVE_DISTANCE_IN) {
                finish(State.DONE, "右移完成");
            } else if (timer.seconds() >= MOVE_TIMEOUT_S) {
                finish(State.FAILED, "右移超时，已停止");
            } else {
                double power = Range.clip(MAX_POWER, 0, 1);
                motors[0].setPower(power);
                motors[1].setPower(-power);
                motors[2].setPower(-power);
                motors[3].setPower(power);
            }
        }
        if (poseApplied && localization.isReady()) shoot.updateAiming(telemetry);
        telemetry.addData("State", state);
        telemetry.addData("Status", status);
        telemetry.addData("Right moved / target (in)", "%.2f / %.2f", movedRight, LEAVE_DISTANCE_IN);
        telemetry.addData("Pinpoint", localization.getDriver().getDeviceStatus());
        telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f", pose.getX(DistanceUnit.INCH),
                pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    private void stopDrive() {
        for (DcMotor motor : motors) if (motor != null) motor.setPower(0);
    }

    private void finish(State result, String message) {
        stopDrive();
        state = result;
        status = message;
    }

    @Override
    public void stop() {
        finish(State.DONE, "已停止");
        if (poseApplied) shoot.saveAimingForTeleOp();
    }
}
