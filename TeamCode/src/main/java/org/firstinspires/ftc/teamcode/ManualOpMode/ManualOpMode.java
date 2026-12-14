package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Imu;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;

/**
 * 正式手动入口。接续自动定位或使用 START1，协调驾驶、取球、云台瞄准和飞轮背板联动。
 * 每帧先更新定位，再处理底盘和送球。子类可覆盖发射相关方法，保留相同的驾驶与定位流程。
 *
 * <p>第一次接手手动程序，建议先找 loop()。OpMode 是驾驶站里能选择的一套程序。FTC 会反复调用 loop()。
 * 按住摇杆时，每一轮都会重新计算输出。
 * init() 只做一次硬件准备。init_loop() 在点 INIT 到按 START 之间反复执行，让定位先准备好。
 *
 * <p>跟着一帧的数据走
 *   1. updatePosition() 刷新 Pinpoint。第一次 READY 时接续自动终点，没有记录就写 START1。
 *   2. RB 仅在车摆到 MANUAL_RESET 指定角落时使用。按下后当前位置就被重写。
 *   3. drive.update() 读摇杆，intake.update() 读按键，返回这次开闸过了多少秒。
 *   4. updateShooter() 更新飞轮、云台和背板，最后把本帧读数一起送到驾驶站。
 *
 * <p>看不懂某个按键时，取球和开闸去 ManualIntake，左右微调云台、上下微调背板留在这里。
 * 同轴两键同时按住会清除对应微调。定位一直未就绪时，loop 会提前返回，先检查驾驶站的定位状态。
 * StaticManualOpMode 覆盖了发射部分的几个方法，所以同一个十字键在两个程序里的含义不同。
 */
@TeleOp(name = "Manual OpMode", group = "Manual")
public class ManualOpMode extends OpMode {

    // 维护距离板位、手动微调及发射补偿
    Board board = new Board();
    // 接收一号手柄的车身坐标系驾驶指令
    Drive drive = new Drive();
    // 独立读取 Hub 偏航角
    Imu imu = new Imu();
    // 管理吸取按键、闸门和送球计时
    ManualIntake intake = new ManualIntake();
    // 负责初始化、刷新及校准场地位姿
    Pinpoint pinpoint = new Pinpoint();
    // 读取定位并更新飞轮速度目标
    Shoot shoot = new Shoot();
    // 由默认发射初始化创建，固定云台的子类可跳过
    private Turret turret;
    // 上一段自动留下的位姿副本，空值表示改用 START1
    private Pose autoPose;
    // 记录定位就绪后是否已写入起点，防止每帧覆盖实际位置
    private boolean startPoseApplied;

    /** 绑定手动所需硬件，取走自动终点，并调用可覆盖的发射初始化。 */
    @Override
    public void init() {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        imu.init(hardwareMap);
        autoPose = pinpoint.initForManual(hardwareMap);
        startPoseApplied = false;
        shoot.init(hardwareMap);
        initShooter();
    }

    // Pinpoint 就绪后只写一次，后续移动和 RB 校准都保留。
    /**
     * 每帧读取 Pinpoint，首次 READY 时应用自动终点或 START1，随后立即刷新读数。
     */
    private void updatePosition() {
        pinpoint.update();
        if (!startPoseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPose(autoPose != null ? autoPose : Position.START_POSE_1);
            startPoseApplied = true;
            pinpoint.update();
        }
    }

    /** 在 INIT 等待期间继续刷新定位并显示起点状态。 */
    @Override
    public void init_loop() {
        updatePosition();
        showInitialization();
    }

    /** 显示位姿来源、传感器就绪状态和当前坐标。 */
    private void showInitialization() {
        telemetry.addData("初始位置", autoPose != null ? "继承自动终点" : "START1");
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        if (!startPoseApplied) telemetry.addLine("等待定位就绪，请保持静止");
        showPose();
        telemetry.update();
    }

    /** 初始化背板和云台，默认开启飞轮的移动预判。 */
    protected void initShooter() {
        board.init(hardwareMap);
        shoot.setShootMode(true);
        turret = new Turret();
        turret.init(hardwareMap);
    }

    /**
     * 按场地位置更新飞轮和云台，用 shotSeconds 同步背板。
     * 返回实测飞轮速度（ticks/s）。
     */
    protected double updateShooter(double shotSeconds) {
        // 飞轮编码器本帧读数，供目标与实际对照
        double velocity = shoot.update();
        turret.update();
        // 左右按键边沿逐档修正云台，同时按住两键清零
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        if(gamepad1.dpad_left && gamepad1.dpad_right) turret.resetFeed();
        else if(left) turret.feedforward(true);
        else if(right) turret.feedforward(false);

        // 上下按键边沿逐档调整板位，同时按住两键清零
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        if(gamepad1.dpad_up && gamepad1.dpad_down) board.resetFeed();
        else if(up) board.feedforward(true);
        else if(down) board.feedforward(false);
        board.update(shotSeconds);
        return velocity;
    }

    /** 定位就绪后处理 RB 校准、驾驶和机构控制，最后统一提交遥测。 */
    @Override
    public void loop() {
        updatePosition();
        if (!startPoseApplied) {
            showInitialization();
            return;
        }
        if (gamepad1.rightBumperWasPressed()) {
            pinpoint.setPose(Position.MANUAL_RESET);
            pinpoint.update();
        }
        // 当前 IMU 偏航角（弧度），本循环的摇杆混控未使用它
        double heading = imu.update();

        drive.update(gamepad1);
        // 开闸后经过的秒数，用于对齐送球和背板补偿
        double shotSeconds = intake.update(gamepad1);
        // 实测转速，目标值由 Shoot 单独保存
        double velocity = updateShooter(shotSeconds);

        telemetry.addData("Distance (in)", "%.2f", Shoot.distance);
        telemetry.addData("Flywheel target / actual (ticks/s)", "%.0f / %.1f", shoot.getTargetVelocity(), velocity);
        telemetry.addData("Board position", "%.3f", board.getPosition());
        addShooterTelemetry();
        showPose();
        telemetry.update();
    }

    /** 追加 Pinpoint 的英寸坐标和角度制航向。 */
    private void showPose() {
        telemetry.addData("X / Y (in)", "%.2f / %.2f", Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", "%.1f", Pinpoint.pp.getHeading(AngleUnit.DEGREES));
    }

    /** 追加两项手调偏移，子类可换成自身模式状态。 */
    protected void addShooterTelemetry() {
        telemetry.addData("Board feed", "%+.3f", board.getFeed());
        telemetry.addData("Turret feed (deg)", "%+.1f", turret.getFeed());
    }

    /** 停止底盘、飞轮和吸取机构，并恢复背板基准位置。 */
    @Override
    public void stop() {
        drive.stop();
        shoot.stop();
        intake.stop();
        board.restore();
    }
}
