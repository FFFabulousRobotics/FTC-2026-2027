package org.firstinspires.ftc.teamcode.Test.Manual;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 底盘开环诊断；不加载射击机构，不清除编码器或 PP 坐标，不做航向纠偏。 */
@TeleOp(name = "Mecanum Test", group = "Test")
public class MecanumTest extends OpMode {
    private enum Mode { WHEEL, DIRECTION, JOYSTICK }

    private static final String[] NAMES = {"lf", "rf", "lb", "rb"};
    private static final String[] LABELS = {"左前", "右前", "左后", "右后"};
    private static final double POWER = 0.30;
    private static final double SLOW_POWER = 0.15;
    private static final double DEADZONE = 0.05;
    private static final double MAX_RUN_SECONDS = 3.0;

    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final int[] encoderStart = new int[4];
    private final double[] commands = new double[4];
    private final ElapsedTime trialTimer = new ElapsedTime();
    private Mode mode = Mode.WHEEL;
    private int wheel;
    private boolean reverse, requireRelease = true, running;
    private double forward, right, turn, denominator = 1, powerLimit = POWER;
    private String action = "无", message = "先松开 R2，再按住使能";
    private IMU imu;
    private GoBildaPinpointDriver pp;
    private Pose2D pose;
    private double heading = Double.NaN, headingStart = Double.NaN;
    private int headingSource, headingStartSource;
    private double poseStartX, poseStartY, poseStartHeading;
    private boolean poseBaseline;

    @Override
    public void init() {
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, NAMES[i]);
            motors[i].setPower(0);
            // 保持与当前 Manual 一致，诊断时不预先“修正”方向。
            motors[i].setDirection(i == 0 || i == 3
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            boolean initialized = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            if (!initialized) imu = null;
        } catch (RuntimeException unavailable) {
            imu = null;
        }
        try {
            pp = hardwareMap.get(GoBildaPinpointDriver.class, "pp");
        } catch (RuntimeException unavailable) {
            pp = null;
        }
        telemetry.setMsTransmissionInterval(100);
        sampleSensors();
        captureBaseline();
        showTelemetry();
    }

    @Override
    public void init_loop() {
        stopDrive();
        sampleSensors();
        showTelemetry();
    }

    @Override
    public void start() {
        stopDrive();
        requireRelease = true;
        sampleSensors();
        captureBaseline();
    }

    @Override
    public void loop() {
        sampleSensors();
        boolean selectionChanged = false;
        if (gamepad1.aWasPressed()) {
            mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
            selectionChanged = true;
        }
        if (mode == Mode.WHEEL && gamepad1.xWasPressed()) {
            wheel = (wheel + 1) % motors.length;
            selectionChanged = true;
        }
        if (mode == Mode.WHEEL && gamepad1.yWasPressed()) {
            reverse = !reverse;
            selectionChanged = true;
        }

        boolean enabled = gamepad1.right_trigger > 0.2;
        powerLimit = gamepad1.left_trigger > 0.2 ? SLOW_POWER : POWER;
        if (gamepad1.b || selectionChanged) {
            stopDrive();
            requireRelease = true;
            message = gamepad1.b ? "B 停止；松开 R2 后重新使能" : "已切换；松开 R2 后重新使能";
        } else if (!enabled) {
            stopDrive();
            requireRelease = false;
            message = "已停止；按住 R2 运行，单次最多 3 秒";
            if (gamepad1.yWasPressed() && mode != Mode.WHEEL) {
                captureBaseline();
                message = "观测起点已重记；未改 PP 坐标和 IMU 零点";
            }
        } else if (requireRelease) {
            stopDrive();
            message = "请先松开 R2";
        } else {
            boolean requested = calculateCommands();
            if (!requested) {
                stopDrive();
                message = "等待明确的方向输入";
            } else if (running && trialTimer.seconds() >= MAX_RUN_SECONDS) {
                stopDrive();
                requireRelease = true;
                message = "已运行 3 秒，停止；松开 R2 后可重测";
            } else {
                if (!running) {
                    captureBaseline();
                    trialTimer.reset();
                    running = true;
                }
                for (int i = 0; i < motors.length; i++) motors[i].setPower(commands[i]);
                message = "运行中：" + action;
            }
        }
        showTelemetry();
    }

    private boolean calculateCommands() {
        forward = right = turn = 0;
        denominator = 1;
        for (int i = 0; i < commands.length; i++) commands[i] = 0;
        if (mode == Mode.WHEEL) {
            commands[wheel] = reverse ? -powerLimit : powerLimit;
            action = LABELS[wheel] + " " + NAMES[wheel] + (reverse ? " 负向" : " 正向");
            return true;
        }
        if (mode == Mode.DIRECTION) {
            int count = (gamepad1.dpad_up ? 1 : 0) + (gamepad1.dpad_down ? 1 : 0)
                    + (gamepad1.dpad_left ? 1 : 0) + (gamepad1.dpad_right ? 1 : 0)
                    + (gamepad1.left_bumper ? 1 : 0) + (gamepad1.right_bumper ? 1 : 0);
            if (count != 1) {
                action = "一次只按一个方向键或肩键";
                return false;
            }
            if (gamepad1.dpad_up) { forward = 1; action = "前进"; }
            if (gamepad1.dpad_down) { forward = -1; action = "后退"; }
            if (gamepad1.dpad_left) { right = -1; action = "左移"; }
            if (gamepad1.dpad_right) { right = 1; action = "右移"; }
            if (gamepad1.left_bumper) { turn = -1; action = "逆时针旋转（预期）"; }
            if (gamepad1.right_bumper) { turn = 1; action = "顺时针旋转（预期）"; }
        } else {
            forward = deadband(-gamepad1.left_stick_y);
            right = deadband(gamepad1.left_stick_x);
            turn = deadband(gamepad1.right_stick_x);
            action = "有头摇杆驾驶";
            if (forward == 0 && right == 0 && turn == 0) return false;
        }
        commands[0] = forward + right + turn;
        commands[1] = forward - right - turn;
        commands[2] = forward - right + turn;
        commands[3] = forward + right - turn;
        for (double command : commands) denominator = Math.max(denominator, Math.abs(command));
        for (int i = 0; i < commands.length; i++) commands[i] *= powerLimit / denominator;
        return true;
    }

    private void sampleSensors() {
        heading = Double.NaN;
        headingSource = 0;
        pose = null;
        if (imu != null) {
            try {
                heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                if (Double.isFinite(heading)) headingSource = 1;
            }
            catch (RuntimeException unavailable) { heading = Double.NaN; }
        }
        if (pp != null) {
            try {
                pp.update();
                if (pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                    pose = pp.getPosition();
                    if (!Double.isFinite(heading)) {
                        heading = pose.getHeading(AngleUnit.DEGREES);
                        if (Double.isFinite(heading)) headingSource = 2;
                    }
                }
            } catch (RuntimeException unavailable) { pose = null; }
        }
    }

    private void captureBaseline() {
        for (int i = 0; i < motors.length; i++) encoderStart[i] = motors[i].getCurrentPosition();
        headingStart = heading;
        headingStartSource = headingSource;
        poseBaseline = pose != null;
        if (poseBaseline) {
            poseStartX = pose.getX(DistanceUnit.CM);
            poseStartY = pose.getY(DistanceUnit.CM);
            poseStartHeading = pose.getHeading(AngleUnit.RADIANS);
        }
    }

    private void stopDrive() {
        forward = right = turn = 0;
        for (int i = 0; i < motors.length; i++) {
            commands[i] = 0;
            if (motors[i] != null) motors[i].setPower(0);
        }
        running = false;
    }

    private void showTelemetry() {
        telemetry.addData("Mecanum Test", "%s | 上限 %.0f%%", mode, powerLimit * 100);
        telemetry.addLine("A 切模式：WHEEL 单轮 → DIRECTION 定向 → JOYSTICK 有头摇杆");
        telemetry.addLine("按住 R2 使能，松开立即停；B 停止；L2 按住降到 15%；每次最多 3 秒");
        if (mode == Mode.WHEEL) {
            telemetry.addData("选择", "%s (%s)，%s", LABELS[wheel], NAMES[wheel], reverse ? "负向" : "正向");
            telemetry.addLine("X 切下一轮，Y 切正负；先逐轮确认物理位置及转向（可架空）");
        } else if (mode == Mode.DIRECTION) {
            telemetry.addLine("方向键：前/后/左/右；L1 逆时针、R1 顺时针；一次只按一个");
        } else telemetry.addLine("左摇杆移动，右摇杆转向；纯横移时看 y、rx 是否为零");
        if (mode != Mode.WHEEL) telemetry.addLine("R2 松开时按 Y：重记观测起点；无自动航向纠偏");
        telemetry.addData("状态", message);
        telemetry.addData("原始摇杆 y / x / rx", "%.3f / %.3f / %.3f",
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        telemetry.addData("混合输入 forward / right / turn", "%.3f / %.3f / %.3f", forward, right, turn);
        telemetry.addData("归一化分母", "%.3f", denominator);
        double minimum = Double.POSITIVE_INFINITY, maximum = 0;
        int driven = 0;
        for (int i = 0; i < motors.length; i++) {
            double velocity = motors[i].getVelocity();
            telemetry.addData(LABELS[i] + " " + NAMES[i], "%s | u %+.2f | Δenc %+d | v %+.1f ticks/s",
                    motors[i].getDirection(), commands[i], motors[i].getCurrentPosition() - encoderStart[i], velocity);
            if (Math.abs(commands[i]) > 0.01) {
                minimum = Math.min(minimum, Math.abs(velocity));
                maximum = Math.max(maximum, Math.abs(velocity));
                driven++;
            }
        }
        if (driven == 4 && mode == Mode.DIRECTION && maximum > 1) {
            telemetry.addData("四轮速度绝对值极差/最大值", "%.1f%%（只作比较，不代表地面速度）",
                    100 * (maximum - minimum) / maximum);
        }
        if (Double.isFinite(heading) && Double.isFinite(headingStart) && headingSource == headingStartSource) {
            telemetry.addData("航向变化", "%+.2f°（%s）", wrapDegrees(heading - headingStart),
                    headingSource == 1 ? "Hub IMU" : "PP");
        } else telemetry.addLine("航向不可用；仍可做单轮和开环底盘检查");
        if (pose != null && poseBaseline) {
            double dx = pose.getX(DistanceUnit.CM) - poseStartX;
            double dy = pose.getY(DistanceUnit.CM) - poseStartY;
            double bodyForward = dx * Math.cos(poseStartHeading) + dy * Math.sin(poseStartHeading);
            double bodyLeft = -dx * Math.sin(poseStartHeading) + dy * Math.cos(poseStartHeading);
            telemetry.addData("PP 起始车身系位移", "前 %+.2f cm / 左 %+.2f cm", bodyForward, bodyLeft);
        }
        telemetry.addLine("PP 仅沿用设备已有参数读取；未校准时位移不能当作准确测量");
        telemetry.addLine("横移预期 u(lf,rf,lb,rb)：右(+,-,-,+)，左(-,+,+,-)");
        telemetry.addLine("同功率不等于同转速；同编码器转速也不保证无打滑");
        telemetry.update();
    }

    private static double deadband(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }

    private static double wrapDegrees(double angle) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(angle)), Math.cos(Math.toRadians(angle))));
    }

    @Override
    public void stop() {
        stopDrive();
    }
}
