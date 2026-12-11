package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.Properties;

/** 场地原点校准后用 PP 测距；手柄调到命中，拍 telemetry 发给王麒翔。 */
@Configurable
@TeleOp(name = "Shoot Board Curve Fit", group = "Tuning")
public class ShootBoardCurveFit extends OpMode {
    public static double TARGET_TICKS_S = 1500;
    public static double SDK_P = 0.0092 * 32767, SDK_F = 0.00020 * 32767;
    private static final double MAX_SPEED = 1900, CLOSED = 0, OPEN = 0.3;
    private static final double DRIVE_POWER = 0.35;
    private final Pinpoint pinpoint = new Pinpoint();
    private final DcMotor[] motors = new DcMotor[4]; // lf, rf, lb, rb
    private final ElapsedTime clock = new ElapsedTime();
    private DcMotorEx flywheel, intake, trans;
    private Servo board, gate;
    private PIDFCoefficients original;
    private Pose2D zeroPose;
    private double boardPosition, distance = Double.NaN, speed, omega;
    private double stableSince = -1, shotStart = -1, zeroSince;
    private double lastTarget = -1, appliedP = Double.NaN, appliedF = Double.NaN;
    private boolean enabled, zeroPending, zeroApplied, ready;
    private String status = "放到 START_POSE_1 原点，车头沿 0°方向；静止后按 A 校准";
    private String pfStatus;

    @Override public void init() {
        clock.reset();
        String[] names = {"lf", "rf", "lb", "rb"};
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, names[i]);
            motors[i].setPower(0);
            motors[i].setDirection(i == 0 || i == 3
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        original = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setMotorEnable();
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake = hardwareMap.get(DcMotorEx.class, "INTAKE");
        trans = hardwareMap.get(DcMotorEx.class, "TRANS");
        for (DcMotorEx motor : new DcMotorEx[]{intake, trans}) {
            motor.setMotorEnable(); motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(CLOSED);
        board = hardwareMap.get(Servo.class, "board");
        boardPosition = 0.0;
        board.setPosition(boardPosition);
        pinpoint.init(hardwareMap);
        loadPf();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    private void loadPf() {
        File file = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_autotune.properties");
        if (!file.isFile()) { pfStatus = "未找到已验收 PF；先运行 Flywheel PF Auto Tuner"; return; }
        try (Reader reader = new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8)) {
            Properties p = new Properties(); p.load(reader);
            double kp = Double.parseDouble(p.getProperty("p", "NaN"));
            double kf = Double.parseDouble(p.getProperty("f", "NaN"));
            if (!"SDK_PIDF".equals(p.getProperty("mode")) || !"true".equals(p.getProperty("passed"))
                    || !Double.isFinite(kp) || !Double.isFinite(kf) || kp < 0 || kf <= 0 || kp > 2000 || kf > 100)
                throw new IllegalArgumentException("PF 文件未通过验证或格式无效");
            SDK_P = kp; SDK_F = kf;
            pfStatus = "已载入复测通过的 SDK P/F";
        } catch (IOException | IllegalArgumentException e) { pfStatus = "PF 文件读取失败：" + e.getMessage(); }
    }

    @Override public void init_loop() {
        updatePosition();
        if (gamepad1.aWasPressed()) requestZero();
        show();
    }

    private void requestZero() {
        if (enabled || shotStart >= 0 || Math.abs(flywheel.getVelocity()) > 50 || driveInput()
                || gamepad1.left_bumper || gamepad1.left_trigger_pressed || gamepad1.right_trigger_pressed) {
            status = "归零前按 B 停止，等飞轮停下并松开摇杆、扳机；机器人必须回到场地原点";
            return;
        }
        stopAll();
        Pose start = Position.START_POSE_1;
        zeroPose = new Pose2D(DistanceUnit.INCH, start.getX(), start.getY(), AngleUnit.RADIANS, start.getHeading());
        zeroApplied = false;
        zeroPending = true;
        zeroSince = clock.seconds();
        distance = Double.NaN;
        Pinpoint.pp.resetPosAndIMU();
        status = "正在校准 PP，保持机器人静止";
    }

    private void updatePosition() {
        pinpoint.update();
        double elapsed = clock.seconds() - zeroSince;
        if (zeroPending && elapsed >= 0.3
                && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            Pinpoint.pp.setPosition(zeroPose);
            pinpoint.update();
            zeroPending = false;
            zeroApplied = true;
            status = "原点已设置；用摇杆移动到测定位置，不要再把当前位置归零";
        } else if (zeroPending && elapsed > 5) {
            zeroPending = false;
            status = "PP 校准超时，检查设备并回原点重新按 A";
        }
        if (positionReady()) {
            distance = Shoot.distance();
            speed = Math.hypot(Pinpoint.pp.getVelX(DistanceUnit.INCH), Pinpoint.pp.getVelY(DistanceUnit.INCH));
            omega = Pinpoint.pp.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        } else {
            distance = Double.NaN;
            speed = omega = Double.NaN;
        }
    }

    private boolean positionReady() {
        return zeroApplied && !zeroPending
                && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    @Override public void loop() {
        updatePosition();
        if (gamepad1.b) { stopAll(); show(); return; }
        if (gamepad1.aWasPressed()) { requestZero(); show(); return; }
        if (!positionReady() || !Double.isFinite(distance) || !Double.isFinite(speed) || !Double.isFinite(omega)) {
            stopAll(); show(); return;
        }
        if (shotStart < 0) {
            drive();
            TARGET_TICKS_S = Double.isFinite(TARGET_TICKS_S) ? Range.clip(TARGET_TICKS_S
                    + 20 * ((gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0)), 0, MAX_SPEED) : 1500;
            int boardStep = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
            if (boardStep != 0) {
                boardPosition = Range.clip(boardPosition + 0.005 * boardStep, 0, 1);
                board.setPosition(boardPosition);
            }
            if (Double.isFinite(SDK_P) && Double.isFinite(SDK_F) && SDK_P >= 0 && SDK_P <= 2000 && SDK_F > 0 && SDK_F <= 100
                    && (SDK_P != appliedP || SDK_F != appliedF)) {
                flywheel.setVelocityPIDFCoefficients(SDK_P, 0, 0, SDK_F);
                appliedP = SDK_P; appliedF = SDK_F; stableSince = -1;
            }
        } else stopDrive();
        if (gamepad1.xWasPressed()) { enabled = !enabled; if (!enabled) cancelShot(); }
        double measured = flywheel.getVelocity();
        if (!Double.isFinite(measured) || measured < -50 || measured > 2200) {
            stopAll(); status = "测速异常或超速，已停止；检查编码器"; show(); return;
        }
        double now = clock.seconds();
        double target = enabled && Double.isFinite(appliedP) ? TARGET_TICKS_S : 0;
        flywheel.setVelocity(target);
        if (target <= 0) flywheel.setPower(0);
        boolean stationary = !driveInput() && speed <= 2 && Math.abs(omega) <= 5;
        if (target != lastTarget || !stationary || Math.abs(measured - target) > 40 || target < 400) stableSince = -1;
        else if (stableSince < 0) stableSince = now;
        lastTarget = target;
        ready = stableSince >= 0 && now - stableSince >= 0.4;
        if (gamepad1.left_bumper) {
            cancelShot(); feed(-1);
        } else {
            if (gamepad1.rightTriggerWasPressed() && shotStart < 0) {
                if (ready) { stopDrive(); shotStart = now; gate.setPosition(OPEN); }
                else status = "等底盘停稳、飞轮稳速后再按 R2";
            }
            if (shotStart >= 0) {
                if (now - shotStart >= 0.55) cancelShot();
                else feed(now - shotStart >= 0.2 ? 1 : 0);
            } else feed(gamepad1.left_trigger_pressed ? 1 : 0);
        }
        show();
    }

    private static double deadband(double value) { return Math.abs(value) < 0.05 ? 0 : value; }
    private boolean driveInput() {
        return deadband(gamepad1.left_stick_x) != 0 || deadband(gamepad1.left_stick_y) != 0
                || deadband(gamepad1.right_stick_x) != 0;
    }
    private void drive() {
        double forward = deadband(-gamepad1.left_stick_y);
        double strafe = deadband(gamepad1.left_stick_x);
        double rotate = deadband(gamepad1.right_stick_x);
        double scale = DRIVE_POWER / Math.max(1, Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate));
        motors[0].setPower((forward + strafe + rotate) * scale);
        motors[1].setPower((forward - strafe - rotate) * scale);
        motors[2].setPower((forward - strafe + rotate) * scale);
        motors[3].setPower((forward + strafe - rotate) * scale);
    }
    private void stopDrive() { for (DcMotor motor : motors) if (motor != null) motor.setPower(0); }
    private void feed(double power) { intake.setPower(power); trans.setPower(power); }
    private void cancelShot() { shotStart = -1; feed(0); gate.setPosition(CLOSED); }
    private void stopAll() {
        enabled = ready = false; stableSince = -1;
        stopDrive();
        if (intake != null) intake.setPower(0);
        if (trans != null) trans.setPower(0);
        shotStart = -1;
        if (gate != null) gate.setPosition(CLOSED);
        if (flywheel != null) { flywheel.setVelocity(0); flywheel.setPower(0); }
    }

    private void show() {
        telemetry.addLine("A：仅在 START_POSE_1 原点、车头 0°时归零；校准期间静止");
        telemetry.addLine("左摇杆平移，右摇杆转向（有头，35%）；X 飞轮开关；B 全停");
        telemetry.addLine("↑/↓ 转速 ±20；→/← 背板 ±0.005（0..1）；L2 吸取，L1 吐球，R2 发射");
        telemetry.addLine("稳定命中后拍本页，发给王麒翔；不用 R1/START 记录或拟合");
        telemetry.addData("PP zero / status", "%s / %s", zeroApplied ? "SET" : zeroPending ? "CALIBRATING" : "NOT SET", Pinpoint.pp.getDeviceStatus());
        telemetry.addData("Distance (PP inch / cm)", "%.2f / %.2f", distance, distance * 2.54);
        if (positionReady()) {
            int target = Pinpoint.pp.getPosX(DistanceUnit.INCH) > Position.MIDDLE ? 2 : 1;
            Pose goal = target == 1 ? Position.SHOOT_POSE_1 : Position.SHOOT_POSE_2;
            telemetry.addData("Target", "SHOOT_POSE_%d (%.2f, %.2f)", target, goal.getX(), goal.getY());
            telemetry.addData("Pose (inch, deg)", "%.2f, %.2f, %.1f", Pinpoint.pp.getPosX(DistanceUnit.INCH),
                    Pinpoint.pp.getPosY(DistanceUnit.INCH), Pinpoint.pp.getHeading(AngleUnit.DEGREES));
        }
        telemetry.addData("Target / actual ticks/s", "%.0f / %.1f", TARGET_TICKS_S, flywheel.getVelocity());
        telemetry.addData("Board position", "%.3f", boardPosition);
        telemetry.addData("SDK P / F (I=D=0)", "%.8f / %.8f", appliedP, appliedF);
        telemetry.addData("Photo state", ready && shotStart < 0 ? "停稳且稳速；确认命中后拍照" : "等待停稳/稳速，或尚未开启飞轮");
        telemetry.addData("Flywheel", enabled ? "ON" : "OFF");
        telemetry.addData("PF", pfStatus);
        telemetry.addLine(status);
        telemetry.update();
    }

    @Override public void stop() {
        stopAll();
        if (flywheel != null && original != null)
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
    }
}
