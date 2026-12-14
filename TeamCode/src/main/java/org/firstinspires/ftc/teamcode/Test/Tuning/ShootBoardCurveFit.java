package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;

/**
 * 采集距离、飞轮目标转速和背板位置三元组，供正式程序更新标定表使用。
 * 按 START1 建立定位，始终量到 GOAL_1。飞轮与板位由操作手设置，便于在同一距离反复试验。
 *
 * <p>想得到 Shoot.SHOT_TABLE 里的一行数据，就从这个程序开始。先按 START1 摆车，记住本测试固定量到 GOAL_1。
 * 按 A 会在当前位置重新写 START1。屏幕 Angle 是车身航向，Distance 是车身中心到目标的英寸距离。
 *
 * <p>左摇杆平移、右摇杆转向。十字键上下每次改变 20 ticks/s，左右每次改变 0.005 板位。
 * X 同时切换飞轮和正向送球。关闭时 LT 可单独正送，LB 反转。B 停止当前输出并清除运行开关。
 * 开局闸门已打开，使用前先确认球和机构状态。
 *
 * <p>停稳后记录 Distance、Board position 和 Target。Current 用来确认是否跟上目标，和 Target 分列记录。
 * 相同距离重复核对后才把新行写进 Shoot，按距离升序排列。这里没有自动保存或自动拟合步骤。
 */
@Configurable
@TeleOp(name = "Shoot Board Curve Fit", group = "Tuning")
public class ShootBoardCurveFit extends OpMode {
    // 当前请求速度（ticks/s），可由面板或十字键修改
    public static double TARGET_TICKS_S = 1500;
    // 手动调整速度时允许的最大目标
    private static final double MAX_SPEED = 1900;
    // 移动寻找采样位置时的底盘功率比例
    private static final double DRIVE_POWER = 0.35;
    // 测量当前位置到第一目标的距离
    private final Pinpoint pinpoint = new Pinpoint();
    // 摇杆控制的底盘
    private final Drive drive = new Drive();
    // 飞轮使用速度指令，吸取和传送使用功率指令
    private DcMotorEx flywheel, intake, trans;
    // 本测试直接写位置的背板舵机
    private Servo board;
    // 当前用于记录的归一化板位
    private double boardPosition;
    // enabled 控制飞轮和联动送球，poseApplied 标记起点是否已写入
    private boolean enabled, poseApplied;

    /** 绑定驱动及机构，设置开闸、收起取花器并准备定位。 */
    @Override public void init() {
        drive.init(hardwareMap);
        flywheel = Shoot.initFlywheel(hardwareMap);
        intake = hardwareMap.get(DcMotorEx.class, "INTAKE");
        trans = hardwareMap.get(DcMotorEx.class, "TRANS");
        // 对吸取和传送统一启用开环模式并清零输出
        for (DcMotorEx motor : new DcMotorEx[]{intake, trans}) {
            motor.setMotorEnable(); motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        // 拟合期间保持闸门常开、Flower 常关。
        hardwareMap.get(Servo.class, "gate").setPosition(0.3);
        hardwareMap.get(Servo.class, "flowertaker").setPosition(0.6);
        board = hardwareMap.get(Servo.class, "board");
        boardPosition = Board.BOARD_INIT_POSITION;
        board.setPosition(boardPosition);
        pinpoint.init(hardwareMap);
        poseApplied = false;
        telemetry.setMsTransmissionInterval(100);
        updatePosition();
        show();
    }

    /** A 键请求重设 START1，定位就绪后写入一次并刷新。 */
    private void updatePosition() {
        if (gamepad1.aWasPressed()) poseApplied = false;
        pinpoint.update();
        if (!poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPose(Position.START_POSE_1);
            poseApplied = true;
            pinpoint.update();
        }
    }

    /** 启动前更新定位和标定读数。 */
    @Override public void init_loop() {
        updatePosition();
        show();
    }

    /** 处理摇杆、转速及板位步进和送球控制，B 或速度异常时清零输出。 */
    @Override public void loop() {
        updatePosition();
        if (gamepad1.b) { stopAll(); show(); return; }
        drive.update(deadband(-gamepad1.left_stick_y), deadband(gamepad1.left_stick_x),
                deadband(gamepad1.right_stick_x), DRIVE_POWER);

        TARGET_TICKS_S = Double.isFinite(TARGET_TICKS_S) ? Range.clip(TARGET_TICKS_S
                + 20 * ((gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0)), 0, MAX_SPEED) : 1500;
        // 右键增加一档，左键减少一档，两键同时按下相互抵消
        int boardStep = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        if (boardStep != 0) {
            boardPosition = Board.clipPosition(boardPosition + 0.005 * boardStep);
            board.setPosition(boardPosition);
        }
        if (gamepad1.xWasPressed()) enabled = !enabled;
        // 用于检查读数有效性及速度范围的编码器值
        double measured = flywheel.getVelocity();
        if (!Double.isFinite(measured) || Math.abs(measured) > 2200) {
            stopAll(); show(); return;
        }
        flywheel.setVelocity(enabled ? TARGET_TICKS_S : 0);
        if (enabled) feed(1);
        else if (gamepad1.left_bumper) feed(-1);
        else if (gamepad1.left_trigger_pressed) feed(1);
        else feed(0);
        show();
    }

    /** 小于摇杆死区的输入归零，减少停车测量时的漂移。 */
    private static double deadband(double value) { return Math.abs(value) < 0.05 ? 0 : value; }

    /** 用相同功率同时驱动入口和传送。 */
    private void feed(double power) { intake.setPower(power); trans.setPower(power); }
    /** 停止底盘和三台机构电机，清除运行开关。 */
    private void stopAll() {
        drive.stop();
        enabled = false;
        if (intake != null) intake.setPower(0);
        if (trans != null) trans.setPower(0);
        if (flywheel != null) flywheel.setVelocity(0);
    }

    /** 显示目标与实际转速、板位、到第一目标的距离和车头角度。 */
    private void show() {
        // 只有起点已写入且设备就绪时才显示距离和角度
        boolean ready = poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        telemetry.addData("Target / Current velocity (ticks/s)", "%.0f / %.1f",
                TARGET_TICKS_S, flywheel.getVelocity());
        telemetry.addData("Board position", "%.3f", boardPosition);
        telemetry.addData("Distance (in)", "%.2f", ready ? Math.hypot(
                Position.GOAL_1.getX() - Pinpoint.pp.getPosX(DistanceUnit.INCH),
                Position.GOAL_1.getY() - Pinpoint.pp.getPosY(DistanceUnit.INCH)) : Double.NaN);
        telemetry.addData("Angle (deg)", "%.1f", ready ? Pinpoint.pp.getHeading(AngleUnit.DEGREES) : Double.NaN);
        telemetry.update();
    }

    /** 结束测试时复用统一的停机流程。 */
    @Override public void stop() {
        stopAll();
    }
}
