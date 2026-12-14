package org.firstinspires.ftc.teamcode.Test.Tuning;

import org.firstinspires.ftc.teamcode.Pinpoint;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * 从零位开始低速驾驶，检查 Pinpoint 坐标、航向及里程轮安装偏移读数。
 * 使用独立的四轮混控和零位定义，不接续自动结束坐标。
 *
 * <p>这一项从相对零点开始，适合核对方向和尺寸。按 A 会把车所在位置重新设为零，场地 START1 在此不参与。
 * INIT 后保持静止等 READY，先沿一条直线移动，量地面距离，和驾驶站 X、Y 的英寸变化对照。
 * 再原地转动，观察航向角和车身中心漂移。单独测一项比边转边走更容易定位问题。
 *
 * <p>forwardPodY 是前向轮在侧向的偏移，strafePodX 是横向轮在前后方向的偏移。
 * 显示的是设备回读值。需要调整时查看 Pinpoint.config，注意毫米与英寸换算。
 * 这里直接做轮功率混合，没有乘正式 Drive 的四轮修正系数。
 */
@TeleOp(name = "Pinpoint Position Tuner", group = "Tuning")
public class PinpointPositionTuner extends OpMode {
    // 摇杆混合后的总功率上限
    private static final double DRIVE_SCALE = 0.4;
    // 用于初始化及 A 键重置的零坐标和零航向
    private static final Pose2D ZERO_POSE =
            new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);

    // 左前、右前、左后、右后四轮电机
    private final DcMotor[] motors = new DcMotor[4];
    // 用于读取状态、位姿及生效偏移的底层设备
    private GoBildaPinpointDriver pinpoint;
    // 负责安装参数和每帧刷新动作的公共封装
    private final Pinpoint localization = new Pinpoint();
    // 首次就绪后是否已写入零位
    private boolean poseApplied;

    /** 设置四轮方向与刹车，配置定位后重置位置及 IMU。 */
    @Override
    public void init() {
        // 与下方混控输出一致的硬件名顺序
        String[] names = {"lf", "rf", "lb", "rb"};
        for (int i = 0; i < motors.length; i++) {
            // 当前轮的设备引用，写入数组后逐一配置
            DcMotor motor = hardwareMap.get(DcMotor.class, names[i]);
            motors[i] = motor;
            // 与 ManualOpMode 一致：lf、rb 反向，rf、lb 正向。
            motor.setDirection(i == 0 || i == 3
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        localization.init(hardwareMap);
        pinpoint = Pinpoint.pp;
        pinpoint.resetPosAndIMU();
        poseApplied = false;
    }

    /** 初始化阶段持续刷新定位，提示静止等待。 */
    @Override
    public void init_loop() {
        updatePoseTelemetry("保持静止，等待 Pinpoint READY");
    }

    /** 就绪后读取摇杆，按 A 重新设零，再写四轮混控功率。 */
    @Override
    public void loop() {
        if (!poseApplied || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            updatePoseTelemetry("保持静止，等待 Pinpoint READY");
            return;
        }
        if (gamepad1.aWasPressed()) {
            pinpoint.setPosition(ZERO_POSE);
        }

        // 左杆向上对应前进正值
        double y = -gamepad1.left_stick_y;
        // 左杆向右对应横移正值
        double x = gamepad1.left_stick_x;
        // 右杆横轴控制转向
        double turn = gamepad1.right_stick_x;
        // 按三项绝对值之和统一缩放，限制混合后的功率
        double scale = DRIVE_SCALE / Math.max(1, Math.abs(y) + Math.abs(x) + Math.abs(turn));

        motors[0].setPower((y + x + turn) * scale);
        motors[1].setPower((y - x - turn) * scale);
        motors[2].setPower((y - x + turn) * scale);
        motors[3].setPower((y + x - turn) * scale);

        updatePoseTelemetry("左摇杆移动，右摇杆转向，A 设置零点");
    }

    /** 刷新定位并显示 controls 提示、设备实际偏移和当前位姿。 */
    private void updatePoseTelemetry(String controls) {
        localization.update();
        if (!poseApplied && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPosition(ZERO_POSE);
            localization.update();
            poseApplied = true;
        }
        // 同一帧的位置与航向，避免各项显示跨帧
        Pose2D pose = pinpoint.getPosition();
        telemetry.addLine(controls);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        // 从设备读回：X 测距轮的 Y 偏移、Y 测距轮的 X 偏移。
        telemetry.addData("forwardPodY applied (in)", "%.4f", pinpoint.getXOffset(DistanceUnit.INCH));
        telemetry.addData("strafePodX applied (in)", "%.4f", pinpoint.getYOffset(DistanceUnit.INCH));
        telemetry.addData("X (in)", "%.2f", pose.getX(DistanceUnit.INCH));
        telemetry.addData("Y (in)", "%.2f", pose.getY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", "%.2f", pose.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    /** 对成功绑定的每一台电机清零。 */
    @Override
    public void stop() {
        for (DcMotor motor : motors) {
            if (motor != null) motor.setPower(0);
        }
    }
}
