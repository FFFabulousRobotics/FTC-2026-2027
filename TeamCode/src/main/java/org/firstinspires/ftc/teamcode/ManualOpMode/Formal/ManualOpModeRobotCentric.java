package org.firstinspires.ftc.teamcode.ManualOpMode.Formal;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "ManualOpMode", group = "Manual")
public class ManualOpModeRobotCentric extends LinearOpMode {
    private static final double GATE_CLOSED = 0.0, GATE_OPEN = 0.3;
    private final DcMotor[] motors = new DcMotor[4]; // lf, rf, lb, rb
    private final Pinpoint localization = new Pinpoint();
    private final Intake intake = new Intake();
    private final Shoot shoot = new Shoot();
    private final Board boardControl = new Board();
    private final ElapsedTime shotTimer = new ElapsedTime();
    protected final Turret turret = new Turret();
    protected Servo board;
    private ServoImplEx gate;
    private boolean shooting, intakeInitialized;
    private double yawOffsetDeg;

    protected boolean isFieldCentric() { return false; }
    protected boolean usesPositionAiming() { return true; }
    protected double drivePowerScale() { return gamepad1.x ? 0.5 : 1.0; }
    protected String turretControlHint() {
        return "炮塔：按住 Y 逆时针 / B 顺时针，松开保留修正；Y+B 清除修正";
    }

    protected void initShooter() {
        shoot.init(hardwareMap);
        boardControl.init(hardwareMap);
        turret.init(hardwareMap, true);
    }

    protected void showShooterSettings() {
        telemetry.addLine("正式模式沿用当前 Shoot 转速算法；背板保持当前位置，等待新标定曲线");
        telemetry.addData("Board command", board.getPosition());
    }

    protected void updateShooter() {
        boolean manual = gamepad1.y != gamepad1.b;
        if (gamepad1.y && gamepad1.b) yawOffsetDeg = 0;
        double direction = (gamepad1.y ? 1 : 0) - (gamepad1.b ? 1 : 0);
        if (positionReady()) {
            telemetry.addData("Flywheel measured (ticks/s)", shoot.update());
            boardControl.update();
            Pose goal = Pinpoint.pp.getPosX(DistanceUnit.INCH) > Position.MIDDLE
                    ? Position.SHOOT_POSE_2 : Position.SHOOT_POSE_1;
            Turret.AimResult aim = turret.update(
                    Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH),
                    Pinpoint.pp.getHeading(AngleUnit.DEGREES),
                    Pinpoint.pp.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES),
                    goal.getX(), goal.getY(), yawOffsetDeg, direction);
            if (aim.manualOverride && aim.hasTarget) yawOffsetDeg = aim.yawOffsetDeg;
            telemetry.addData("Distance (in)", Shoot.distance);
            telemetry.addData("Turret angle / trim (deg)", "%.1f / %.1f", aim.turretAngleDeg, yawOffsetDeg);
        } else {
            shoot.stop();
            if (manual) turret.updateManual(direction);
            telemetry.addLine("PP 未就绪：暂停自动转速和瞄准，底盘和手动云台仍可控制");
        }
    }

    protected void stopShooter() { shoot.stop(); }

    private boolean positionReady() {
        return Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private void updateLocalization() {
        if (usesPositionAiming()) localization.update();
    }

    @Override
    public void runOpMode() {
        IMU imu = null;
        try {
            String[] names = {"lf", "rf", "lb", "rb"};
            for (int i = 0; i < motors.length; i++) {
                motors[i] = hardwareMap.get(DcMotor.class, names[i]);
                motors[i].setPower(0);
                motors[i].setDirection(i == 0 || i == 3
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            gate = hardwareMap.get(ServoImplEx.class, "gate");
            gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
            gate.setDirection(Servo.Direction.FORWARD);
            gate.setPosition(GATE_CLOSED);
            gate.setPwmEnable();
            board = hardwareMap.get(Servo.class, "board");
            // 不写背板位置；Static 只有方向键调整时才下发位置。
            intake.init(hardwareMap);
            intakeInitialized = true;
            if (usesPositionAiming()) localization.init(hardwareMap);
            initShooter();
            if (isFieldCentric()) {
                imu = hardwareMap.get(IMU.class, "imu");
                imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            }
            while (opModeInInit()) {
                updateLocalization();
                telemetry.addLine(isFieldCentric() ? "无头模式：A 重设前方" : "有头模式");
                telemetry.addLine("L2 吸取；R2 发射；按住 L1 取消发射并吐球；按住 X 底盘半速");
                telemetry.addLine(turretControlHint());
                showShooterSettings();
                telemetry.addLine("等待 START；沿用 PP 场地坐标");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            if (imu != null) imu.resetYaw(); // 只重设驾驶前方，不重设 PP。
            shooting = false;
            while (opModeIsActive()) {
                updateLocalization();
                double forward = -gamepad1.left_stick_y;
                double right = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;
                if (imu != null) {
                    if (gamepad1.aWasPressed()) imu.resetYaw();
                    double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                    double robotRight = right * Math.cos(heading) + forward * Math.sin(heading);
                    forward = -right * Math.sin(heading) + forward * Math.cos(heading);
                    right = robotRight;
                    telemetry.addData("Drive heading (deg)", Math.toDegrees(heading));
                }
                double scale = drivePowerScale()
                        / Math.max(1, Math.abs(forward) + Math.abs(right) + Math.abs(turn));
                motors[0].setPower((forward + right + turn) * scale);
                motors[1].setPower((forward - right - turn) * scale);
                motors[2].setPower((forward - right + turn) * scale);
                motors[3].setPower((forward + right - turn) * scale);
                updateShooter();
                if (gamepad1.left_bumper) {
                    shooting = false;
                    gate.setPosition(GATE_CLOSED);
                    intake.kick();
                } else {
                    if (gamepad1.rightTriggerWasPressed() && !shooting) {
                        shooting = true;
                        shotTimer.reset();
                        gate.setPosition(GATE_OPEN);
                    }
                    if (shooting) {
                        double duration = usesPositionAiming() && positionReady() && Shoot.distance > 115 ? 0.6 : 0.55;
                        if (shotTimer.seconds() >= duration) {
                            shooting = false;
                            gate.setPosition(GATE_CLOSED);
                            intake.stop();
                        } else if (shotTimer.seconds() >= 0.2) intake.feed();
                        else intake.stop();
                    } else if (gamepad1.left_trigger_pressed) intake.intake();
                    else intake.stop();
                }
                if (usesPositionAiming()) {
                    Pose2D pose = Pinpoint.pp.getPosition();
                    telemetry.addData("Pose (in, deg)", "%.2f, %.2f, %.1f", pose.getX(DistanceUnit.INCH),
                            pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
                    telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
                }
                showShooterSettings();
                telemetry.addData("Feed", shooting ? "SHOOTING" : "IDLE");
                telemetry.update();
                idle();
            }
        } finally {
            for (DcMotor motor : motors) if (motor != null) motor.setPower(0);
            if (gate != null) gate.setPosition(GATE_CLOSED);
            stopShooter();
            if (intakeInitialized) intake.stop();
        }
    }
}
