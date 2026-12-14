package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.changes;
import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.drawCurrent;
import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.drawCurrentAndHistory;
import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.follower;
import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.stopRobot;
import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.telemetryM;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.*;
import com.pedropathing.math.*;
import com.pedropathing.paths.*;
import com.pedropathing.telemetry.SelectableOpMode;
import com.pedropathing.util.*;
import static com.pedropathing.math.MathFunctions.quadraticFit;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

/**
 * Pedro 调参菜单及其子程序。驾驶站只显示一个 Tuning 入口，选择菜单后才会运行对应的小测试。
 * 先看构造器里的文件夹和测试名，用右侧的类名在本文件中搜索，就能跳到实际执行的 init、start 和 loop。
 *
 * <p>第一次调底盘建议按这个次序看，详细测法在同目录的 AutoTuningCourse.md。
 *   Localization 先看手推时 X、Y、航向的方向和距离，再检查原地旋转时中心是否漂移。
 *   Automatic 测前进、横移速度和零功率减速度。这些项目会让底盘自己跑，按 START 前先留足行程。
 *   Manual 把平移、航向、驱动和向心修正分开看。这里的手调是人观察结果调参数，车仍可能自动行驶。
 *   Tests 用直线、三角和圆形检查调整后的综合表现。Swerve 是舵轮项目，本车配置是麦克纳姆轮。
 *
 * <p>例如在菜单找到 Forward Velocity Tuner，跳到 ForwardVelocityTuner 类。
 * start() 准备速度窗口 → loop() 前进并保留最近样本 → 到终点停车求平均 → A 临时采用读数。
 * 重新创建跟随器时会读取 Constants。确认数值可以重复测出后，核对是否已写回对应配置。
 *
 * <p>图上的小圆和轨迹由文件末尾的 Drawing 绘制。若位置显示有误，先比较文字坐标与实车，
 * 再区分定位读数问题和绘图问题。绘制半径只影响画面，不能用它改变机器人实际避障范围。
 *
 * This is the Tuning class. It contains a selection menu for various tuning OpModes.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @version 1.0, 6/26/2025
 */
@Configurable
@TeleOp(name = "Tuning", group = "Pedro Pathing")
public class Tuning extends SelectableOpMode {
    // 当前测试的 Pedro 跟随器，提供定位与底盘控制
    public static Follower follower;

    // 由跟随器维护的历史位姿，供 Panel 连线
    @IgnoreConfigurable
    static PoseHistory poseHistory;

    // 汇集当前测试的文字遥测并转发到驾驶站
    @IgnoreConfigurable
    static TelemetryManager telemetryM;

    // 按 A 临时采用参数时追加的变更摘要
    @IgnoreConfigurable
    static ArrayList<String> changes = new ArrayList<>();

    /** 注册定位、自动测量、手调、路线测试及舵轮菜单，构造器本身不运行测试。 */
    public Tuning() {
        super("Select a Tuning OpMode", s -> {
            s.folder("Localization", l -> {
                l.add("Localization Test", LocalizationTest::new);
                l.add("Offsets Tuner", OffsetsTuner::new);
                l.add("Forward Tuner", ForwardTuner::new);
                l.add("Lateral Tuner", LateralTuner::new);
                l.add("Turn Tuner", TurnTuner::new);
            });
            s.folder("Automatic", a -> {
                a.add("Forward Velocity Tuner", ForwardVelocityTuner::new);
                a.add("Lateral Velocity Tuner", LateralVelocityTuner::new);
                a.add("Forward Zero Power Acceleration Tuner", ForwardZeroPowerAccelerationTuner::new);
                a.add("Lateral Zero Power Acceleration Tuner", LateralZeroPowerAccelerationTuner::new);
                a.add("Predictive Braking Tuner", PredictiveBrakingTuner::new);
            });
            s.folder("Manual", p -> {
                p.add("Translational Tuner", TranslationalTuner::new);
                p.add("Heading Tuner", HeadingTuner::new);
                p.add("Drive Tuner", DriveTuner::new);
                p.add("Centripetal Tuner", CentripetalTuner::new);
            });
            s.folder("Tests", p -> {
                p.add("Line", Line::new);
                p.add("Triangle", Triangle::new);
                p.add("Circle", Circle::new);
            });
            s.folder("Swerve", p-> {
                p.add("Analog Min / Max Tuner", AnalogMinMaxTuner::new);
                p.add("Swerve Offsets Test", SwerveOffsetsTest::new);
                p.add("Swerve Turn Test", SwerveTurnTest::new);
            });
        });
    }

    /** 每次选中时重新创建跟随器，初始化位姿、轨迹和遥测管理器。 */
    @Override
    public void onSelect() {
        if (follower == null) {
            follower = Constants.createFollower(hardwareMap);
            PanelsConfigurables.INSTANCE.refreshClass(this);
        } else {
            follower = Constants.createFollower(hardwareMap);
        }

        follower.setStartingPose(new Pose());

        poseHistory = follower.getPoseHistory();

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    /** 菜单框架提供的日志回调，当前未额外处理传入的 lines。 */
    @Override
    public void onLog(List<String> lines) {}

    /** 绘制当前车位并发送本帧数据，绘制失败时保留原始异常。 */
    public static void drawCurrent() {
        try {
            Drawing.drawRobot(follower.getPose());
            Drawing.sendPacket();
        } catch (Exception e) {
            throw new RuntimeException("Drawing failed " + e);
        }
    }

    /** 先画历史轨迹，再画当前位置并一起提交给 Panel。 */
    public static void drawCurrentAndHistory() {
        Drawing.drawPoseHistory(poseHistory);
        drawCurrent();
    }

    /**
     * 切换到手动输出并把平移和转向请求都设为零。
     * This creates a full stop of the robot by setting the drive motors to run at 0 power.
     */
    public static void stopRobot() {
        follower.startTeleopDrive(true);
        follower.setTeleOpDrive(0,0,0,true);
    }
}

/**
 * 定位检查。手动驾驶，观察车身在 Panel 的位置和方向是否与实际运动一致。
 *
 * This is the LocalizationTest OpMode. This is basically just a simple drive attached to a
 * PoseUpdater. The OpMode will print out the robot's pose to telemetry as well as draw the robot.
 * You should use this to check the robot's localization.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @author Kabir Goyal
 * @version 1.0, 5/6/2024
 */
class LocalizationTest extends OpMode {
    // 是否额外输出底盘调试字符串
    boolean debugStringEnabled = false;

    /** 将定位测试的起点设在图中的参考中心。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72,72));
    }

    /**
     * 启动前用 A 切换调试显示，更新定位图和操作说明。
     * This initializes the PoseUpdater, the drive motors, and the Panels telemetry.
     */
    @Override
    public void init_loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }


        telemetryM.debug("This will print your robot's position to telemetry while "
                + "allowing robot control through a basic drive on gamepad 1.");
        telemetryM.debug("Drivetrain debug string " + (((debugStringEnabled) ? "enabled" : "disabled")) +
                " (press gamepad a to toggle)");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 进入手动驾驶并刷新一次定位。 */
    @Override
    public void start() {
        follower.startTeleopDrive();
        follower.update();
    }

    /**
     * 读取一号手柄、更新跟随器，按需显示底盘详情并绘制运动历史。
     *
     * This updates the robot's pose estimate, the simple drive, and updates the
     * Panels telemetry with the robot's position as well as draws the robot's position.
     */
    @Override
    public void loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }

        follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, true);
        follower.update();

        telemetryM.debug("x:" + follower.getPose().getX());
        telemetryM.debug("y:" + follower.getPose().getY());
        telemetryM.debug("heading:" + follower.getPose().getHeading());
        telemetryM.debug("total heading:" + follower.getTotalHeading());
        if (debugStringEnabled) {
            telemetryM.debug("Drivetrain Debug String:\n" +
                    follower.getDrivetrain().debugString());
        }
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}

/**
 * 前进距离标定。沿 X 方向移动已知距离，比较测量值和尺量值。
 *
 * This is the ForwardTuner OpMode. This tracks the forward movement of the robot and displays the
 * necessary ticks to inches multiplier. This displayed multiplier is what's necessary to scale the
 * robot's current distance in ticks to the specified distance in inches. So, to use this, run the
 * tuner, then pull/push the robot to the specified distance using a ruler on the ground. When you're
 * at the end of the distance, record the ticks to inches multiplier. Feel free to run multiple trials
 * and average the results. Then, input the multiplier into the forward ticks to inches in your
 * localizer of choice.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @version 1.0, 5/6/2024
 */
class ForwardTuner extends OpMode {
    // 现场量好的前进距离（英寸），用作倍率计算的参考
    public static double DISTANCE = 48;

    /** 设置参考位置并绘制初始车位。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72,72));
        follower.update();
        drawCurrent();
    }

    /**
     * 在 INIT 期间显示前向标定操作和起始位置。
     * This initializes the PoseUpdater as well as the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("Pull your robot forward " + DISTANCE + " inches. Your forward ticks to inches will be shown on the telemetry.");
        telemetryM.update(telemetry);
        drawCurrent();
    }

    /**
     * 使用当前 X 读数和已有前向倍率计算候选换算系数，同时显示轨迹。
     *
     * This updates the robot's pose estimate, and updates the Panels telemetry with the
     * calculated multiplier and draws the robot.
     */
    @Override
    public void loop() {
        follower.update();

        telemetryM.debug("Distance Moved: " + follower.getPose().getX());
        telemetryM.debug("The multiplier will display what your forward ticks to inches should be to scale your current distance to " + DISTANCE + " inches.");
        telemetryM.debug("Multiplier: " + (DISTANCE / (follower.getPose().getX() / follower.getPoseTracker().getLocalizer().getForwardMultiplier())));
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}

/**
 * 横向距离标定。沿 Y 方向平移，尽量保持车身朝向不变。
 *
 * This is the LateralTuner OpMode. This tracks the strafe movement of the robot and displays the
 * necessary ticks to inches multiplier. This displayed multiplier is what's necessary to scale the
 * robot's current distance in ticks to the specified distance in inches. So, to use this, run the
 * tuner, then pull/push the robot to the specified distance using a ruler on the ground. When you're
 * at the end of the distance, record the ticks to inches multiplier. Feel free to run multiple trials
 * and average the results. Then, input the multiplier into the strafe ticks to inches in your
 * localizer of choice.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @version 2.0, 6/26/2025
 */
class LateralTuner extends OpMode {
    // 实际横向移动的参考距离（英寸）
    public static double DISTANCE = 48;

    /** 设定初始坐标并刷新图上的起点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72,72));
        follower.update();
        drawCurrent();
    }

    /**
     * 显示横移测量提示及当前车位。
     * This initializes the PoseUpdater as well as the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("Pull your robot to the right " + DISTANCE + " inches. Your strafe ticks to inches will be shown on the telemetry.");
        telemetryM.update(telemetry);
        drawCurrent();
    }

    /**
     * 根据 Y 读数和定位器已有横向倍率计算候选换算系数。
     *
     * This updates the robot's pose estimate, and updates the Panels telemetry with the
     * calculated multiplier and draws the robot.
     */
    @Override
    public void loop() {
        follower.update();

        telemetryM.debug("Distance Moved: " + follower.getPose().getY());
        telemetryM.debug("The multiplier will display what your strafe ticks to inches should be to scale your current distance to " + DISTANCE + " inches.");
        telemetryM.debug("Multiplier: " + (DISTANCE / (follower.getPose().getY() / follower.getPoseTracker().getLocalizer().getLateralMultiplier())));
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}

/**
 * 转角标定。比较实际旋转角度和定位器累计航向，使用累计值以保留整圈信息。
 *
 * This is the TurnTuner OpMode. This tracks the turning movement of the robot and displays the
 * necessary ticks to inches multiplier. This displayed multiplier is what's necessary to scale the
 * robot's current angle in ticks to the specified angle in radians. So, to use this, run the
 * tuner, then pull/push the robot to the specified angle using a protractor or lines on the ground.
 * When you're at the end of the angle, record the ticks to inches multiplier. Feel free to run
 * multiple trials and average the results. Then, input the multiplier into the turning ticks to
 * radians in your localizer of choice.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @version 1.0, 5/6/2024
 */
class TurnTuner extends OpMode {
    // 真实转过的角度，单位为弧度，默认一整圈
    public static double ANGLE = 2 * Math.PI;

    /** 初始化参考位姿并刷新定位。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72,72));
        follower.update();
        drawCurrent();
    }

    /**
     * 显示旋转标定说明及初始方向。
     * This initializes the PoseUpdater as well as the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("Turn your robot " + ANGLE + " radians. Your turn ticks to inches will be shown on the telemetry.");
        telemetryM.update(telemetry);

        drawCurrent();
    }

    /**
     * 读取累计角和转向换算倍率，计算对应参考角度的建议值。
     *
     * This updates the robot's pose estimate, and updates the Panels telemetry with the
     * calculated multiplier and draws the robot.
     */
    @Override
    public void loop() {
        follower.update();

        telemetryM.debug("Total Angle: " + follower.getTotalHeading());
        telemetryM.debug("The multiplier will display what your turn ticks to inches should be to scale your current angle to " + ANGLE + " radians.");
        telemetryM.debug("Multiplier: " + (ANGLE / (follower.getTotalHeading() / follower.getPoseTracker().getLocalizer().getTurningMultiplier())));
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}

/**
 * 前向速度标定。底盘自动前进，使用接近终点前的速度样本估算前向能力。
 *
 * This is the ForwardVelocityTuner autonomous follower OpMode. This runs the robot forwards at max
 * power until it reaches some specified distance. It records the most recent velocities, and on
 * reaching the end of the distance, it averages them and prints out the velocity obtained. It is
 * recommended to run this multiple times on a full battery to get the best results. What this does
 * is, when paired with StrafeVelocityTuner, allows FollowerConstants to create a Vector that
 * empirically represents the direction your wheels actually prefer to go in, allowing for
 * more accurate following.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @version 1.0, 3/13/2024
 */
class ForwardVelocityTuner extends OpMode {
    // 最近一段前向速率的滑动窗口，加入新读数时移除最旧样本
    private final ArrayList<Double> velocities = new ArrayList<>();
    // 前向测速的参考行程（英寸）
    public static double DISTANCE = 48;
    // 用于求平均的最近样本数
    public static double RECORD_NUMBER = 10;

    // 达到测量终点后停止驱动，转为显示结果
    private boolean end;

    /** 给前向行程判断设置参考起点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 提示预留前向运动空间并绘制当前车位。
     * This initializes the drive motors as well as the cache of velocities and the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("The robot will run at 1 power until it reaches " + DISTANCE + " inches forward.");
        telemetryM.debug("Make sure you have enough room, since the robot has inertia after cutting power.");
        telemetryM.debug("After running the distance, the robot will cut power from the drivetrain and display the forward velocity.");
        telemetryM.debug("Press B on game pad 1 to stop.");
        telemetryM.debug("pose", follower.getPose());
        telemetryM.update(telemetry);

        follower.update();
        drawCurrent();
    }

    /**
     * 为取样窗口填入初值，进入直接驱动模式。
     * This starts the OpMode by setting the drive motors to run forward at full power.
     */
    @Override
    public void start() {
        for (int i = 0; i < RECORD_NUMBER; i++) {
            velocities.add(0.0);
        }
        follower.startTeleopDrive(true);
        follower.update();
        end = false;
    }

    /**
     * 沿X轴测速，结束后显示窗口均值，按 A 可临时应用前向速度参数。
     *
     * This runs the OpMode. At any point during the running of the OpMode, pressing B on
     * game pad 1 will stop the OpMode. This continuously records the RECORD_NUMBER most recent
     * velocities, and when the robot has run forward enough, these last velocities recorded are
     * averaged and printed.
     */
    @Override
    public void loop() {
        if (gamepad1.bWasPressed()) {
            stopRobot();
            requestOpModeStop();
        }

        follower.update();
        drawCurrentAndHistory();


        if (!end) {
            if (Math.abs(follower.getPose().getX()) > (DISTANCE + 72)) {
                end = true;
                stopRobot();
            } else {
                follower.setTeleOpDrive(1,0,0,true);
                //double currentVelocity = Math.abs(follower.getVelocity().getXComponent());
                // 本次前向速度的绝对值（英寸每秒）
                double currentVelocity = Math.abs(follower.poseTracker.getLocalizer().getVelocity().getX());
                velocities.add(currentVelocity);
                velocities.remove(0);
            }
        } else {
            stopRobot();
            // 窗口内所有速度样本的算术平均值
            double average = 0;
            for (double velocity : velocities) {
                average += velocity;
            }
            average /= velocities.size();
            telemetryM.debug("Forward Velocity: " + average);
            telemetryM.debug("\n");
            telemetryM.debug("Press A to set the Forward Velocity temporarily (while robot remains on).");

            for (int i = 0; i < velocities.size(); i++) {
                telemetry.addData(String.valueOf(i), velocities.get(i));
            }

            telemetryM.update(telemetry);
            telemetry.update();

            if (gamepad1.aWasPressed()) {
                follower.setXVelocity(average);
                // 把本次临时采用的前向速度追加到变更列表
                String message = "XMovement: " + average;
                changes.add(message);
            }
        }
    }
}

/**
 * 横移速度标定。读取沿场地横轴的速度投影，减少其他方向分量的干扰。
 *
 * This is the StrafeVelocityTuner autonomous follower OpMode. This runs the robot right at max
 * power until it reaches some specified distance. It records the most recent velocities, and on
 * reaching the end of the distance, it averages them and prints out the velocity obtained. It is
 * recommended to run this multiple times on a full battery to get the best results. What this does
 * is, when paired with ForwardVelocityTuner, allows FollowerConstants to create a Vector that
 * empirically represents the direction your wheels actually prefer to go in, allowing for
 * more accurate following.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @version 1.0, 3/13/2024
 */
class LateralVelocityTuner extends OpMode {
    // 最近一段横向速率的滑动窗口，加入新读数时移除最旧样本
    private final ArrayList<Double> velocities = new ArrayList<>();

    // 横向测速的参考行程（英寸）
    public static double DISTANCE = 48;
    // 用于求平均的最近样本数
    public static double RECORD_NUMBER = 10;

    // 达到测量终点后停止驱动，转为显示结果
    private boolean end;

    /** 给横向行程判断设置参考起点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 提示预留横向运动空间并绘制当前车位。
     *
     * This initializes the drive motors as well as the cache of velocities and the Panels
     * telemetryM.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("The robot will run at 1 power until it reaches " + DISTANCE + " inches to the right.");
        telemetryM.debug("Make sure you have enough room, since the robot has inertia after cutting power.");
        telemetryM.debug("After running the distance, the robot will cut power from the drivetrain and display the strafe velocity.");
        telemetryM.debug("Press B on Gamepad 1 to stop.");
        telemetryM.update(telemetry);

        follower.update();
        drawCurrent();
    }

    /**
     * 为取样窗口填入初值，进入直接驱动模式。
     * This starts the OpMode by setting the drive motors to run right at full power.
     */
    @Override
    public void start() {
        for (int i = 0; i < RECORD_NUMBER; i++) {
            velocities.add(0.0);
        }
        follower.startTeleopDrive(true);
        follower.update();
    }

    /**
     * 沿Y轴测速，结束后显示窗口均值，按 A 可临时应用横向速度参数。
     *
     * This runs the OpMode. At any point during the running of the OpMode, pressing B on
     * game pad1 will stop the OpMode. This continuously records the RECORD_NUMBER most recent
     * velocities, and when the robot has run sideways enough, these last velocities recorded are
     * averaged and printed.
     */
    @Override
    public void loop() {
        if (gamepad1.bWasPressed()) {
            stopRobot();
            requestOpModeStop();
        }

        follower.update();
        drawCurrentAndHistory();

        if (!end) {
            if (Math.abs(follower.getPose().getY()) > (DISTANCE + 72)) {
                end = true;
                stopRobot();
            } else {
                follower.setTeleOpDrive(0,1,0,true);
                // 本次横向速度的绝对值（英寸每秒）
                double currentVelocity = Math.abs(follower.getVelocity().dot(new Vector(1, Math.PI / 2)));
                velocities.add(currentVelocity);
                velocities.remove(0);
            }
        } else {
            stopRobot();
            // 窗口内所有速度样本的算术平均值
            double average = 0;
            for (double velocity : velocities) {
                average += velocity;
            }
            average /= velocities.size();

            telemetryM.debug("Strafe Velocity: " + average);
            telemetryM.debug("\n");
            telemetryM.debug("Press A to set the Lateral Velocity temporarily (while robot remains on).");
            telemetryM.update(telemetry);

            if (gamepad1.aWasPressed()) {
                follower.setYVelocity(average);
                // 把本次临时采用的横向速度追加到变更列表
                String message = "YMovement: " + average;
                changes.add(message);
            }
        }
    }
}

/**
 * 前进零功率减速度标定。达到设定速度后撤掉驱动，统计滑行期间的速度变化。
 *
 * This is the ForwardZeroPowerAccelerationTuner autonomous follower OpMode. This runs the robot
 * forward until a specified velocity is achieved. Then, the robot cuts power to the motors, setting
 * them to zero power. The deceleration, or negative acceleration, is then measured until the robot
 * stops. The accelerations across the entire time the robot is slowing down is then averaged and
 * that number is then printed. This is used to determine how the robot will decelerate in the
 * forward direction when power is cut, making the estimations used in the calculations for the
 * drive Vector more accurate and giving better braking at the end of Paths.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/13/2024
 */
class ForwardZeroPowerAccelerationTuner extends OpMode {
    // 撤掉前进指令后逐帧估计的加速度样本
    private final ArrayList<Double> accelerations = new ArrayList<>();
    // 开始测量滑行的前进速度阈值（英寸每秒）
    public static double VELOCITY = 30;

    // 上帧的投影速度，用于求速度差
    private double previousVelocity;
    // 上帧的采样时刻（纳秒）
    private long previousTimeNano;

    // 为真表示已撤掉驱动，正在采集滑行数据
    private boolean stopping;
    // 速度低于结束阈值后切换到结果展示
    private boolean end;

    /** 设定前进减速测试的初始位置。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 显示前进测试说明并更新场地预览。
     * This initializes the drive motors as well as the Panels telemetryM.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("The robot will run forward until it reaches " + VELOCITY + " inches per second.");
        telemetryM.debug("Then, it will cut power from the drivetrain and roll to a stop.");
        telemetryM.debug("Make sure you have enough room.");
        telemetryM.debug("After stopping, the forward zero power acceleration (natural deceleration) will be displayed.");
        telemetryM.debug("Press B on Gamepad 1 to stop.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /**
     * 切换到直接控制，让底盘开始前进加速。
     * This starts the OpMode by setting the drive motors to run forward at full power.
     */
    @Override
    public void start() {
        follower.startTeleopDrive(false);
        follower.update();
        follower.setTeleOpDrive(1,0,0,true);
    }

    /**
     * 达到速度阈值后撤掉驱动，用速度差除以时间差估算前进加速度。按 A 临时应用均值。
     *
     * This runs the OpMode. At any point during the running of the OpMode, pressing B on
     * game pad 1 will stop the OpMode. When the robot hits the specified velocity, the robot will
     * record its deceleration / negative acceleration until it stops. Then, it will average all the
     * recorded deceleration / negative acceleration and print that value.
     */
    @Override
    public void loop() {
        if (gamepad1.bWasPressed()) {
            stopRobot();
            requestOpModeStop();
        }

        follower.update();
        drawCurrentAndHistory();

        // 前进方向的单位向量，用于从场地速度取出对应分量
        Vector heading = new Vector(1.0, follower.getPose().getHeading());
        if (!end) {
            if (!stopping) {
                if (follower.getVelocity().dot(heading) > VELOCITY) {
                    previousVelocity = follower.getVelocity().dot(heading);
                    previousTimeNano = System.nanoTime();
                    stopping = true;
                    follower.setTeleOpDrive(0,0,0,true);
                }
            } else {
                // 本帧沿前进方向的速率（英寸每秒）
                double currentVelocity = follower.getVelocity().dot(heading);
                accelerations.add((currentVelocity - previousVelocity) / ((System.nanoTime() - previousTimeNano) / Math.pow(10.0, 9)));
                previousVelocity = currentVelocity;
                previousTimeNano = System.nanoTime();
                if (currentVelocity < follower.getConstraints().getVelocityConstraint()) {
                    end = true;
                }
            }
        } else {
            // 滑行阶段各帧加速度的平均值（in/s²）
            double average = 0;
            for (double acceleration : accelerations) {
                average += acceleration;
            }
            average /= accelerations.size();

            telemetryM.debug("Forward Zero Power Acceleration (Deceleration): " + average);
            telemetryM.debug("\n");
            telemetryM.debug("Press A to set the Forward Zero Power Acceleration temporarily (while robot remains on).");
            telemetryM.update(telemetry);

            if (gamepad1.aWasPressed()) {
                follower.getConstants().setForwardZeroPowerAcceleration(average);
                // 本次临时采用的前进减速度记录
                String message = "Forward Zero Power Acceleration: " + average;
                changes.add(message);
            }
        }
    }
}

/**
 * 横移零功率减速度标定。用侧向速度的绝对值计算滑行减速，避免左右方向符号干扰。
 *
 * This is the LateralZeroPowerAccelerationTuner autonomous follower OpMode. This runs the robot
 * to the right until a specified velocity is achieved. Then, the robot cuts power to the motors, setting
 * them to zero power. The deceleration, or negative acceleration, is then measured until the robot
 * stops. The accelerations across the entire time the robot is slowing down is then averaged and
 * that number is then printed. This is used to determine how the robot will decelerate in the
 * forward direction when power is cut, making the estimations used in the calculations for the
 * drive Vector more accurate and giving better braking at the end of Paths.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @author Baron Henderson - 20077 The Indubitables
 * @version 1.0, 3/13/2024
 */
class LateralZeroPowerAccelerationTuner extends OpMode {
    // 撤掉横移指令后逐帧估计的加速度样本
    private final ArrayList<Double> accelerations = new ArrayList<>();
    // 开始测量滑行的横移速度阈值（英寸每秒）
    public static double VELOCITY = 30;
    // 上帧的投影速度，用于求速度差
    private double previousVelocity;
    // 上帧的采样时刻（纳秒）
    private long previousTimeNano;
    // 为真表示已撤掉驱动，正在采集滑行数据
    private boolean stopping;
    // 速度低于结束阈值后切换到结果展示
    private boolean end;

    /** 设定横移减速测试的初始位置。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 显示横移测试说明并更新场地预览。
     * This initializes the drive motors as well as the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("The robot will run to the right until it reaches " + VELOCITY + " inches per second.");
        telemetryM.debug("Then, it will cut power from the drivetrain and roll to a stop.");
        telemetryM.debug("Make sure you have enough room.");
        telemetryM.debug("After stopping, the lateral zero power acceleration (natural deceleration) will be displayed.");
        telemetryM.debug("Press B on game pad 1 to stop.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /**
     * 切换到直接控制，让底盘开始横移加速。
     * This starts the OpMode by setting the drive motors to run forward at full power.
     */
    @Override
    public void start() {
        follower.startTeleopDrive(false);
        follower.update();
        follower.setTeleOpDrive(0,1,0,true);
    }

    /**
     * 达到速度阈值后撤掉驱动，用速度差除以时间差估算横移加速度。按 A 临时应用均值。
     *
     * This runs the OpMode. At any point during the running of the OpMode, pressing B on
     * game pad 1 will stop the OpMode. When the robot hits the specified velocity, the robot will
     * record its deceleration / negative acceleration until it stops. Then, it will average all the
     * recorded deceleration / negative acceleration and print that value.
     */
    @Override
    public void loop() {
        if (gamepad1.bWasPressed()) {
            stopRobot();
            requestOpModeStop();
        }

        follower.update();
        drawCurrentAndHistory();

        // 横移方向的单位向量，用于从场地速度取出对应分量
        Vector heading = new Vector(1.0, follower.getPose().getHeading() - Math.PI / 2);
        if (!end) {
            if (!stopping) {
                if (Math.abs(follower.getVelocity().dot(heading)) > VELOCITY) {
                    previousVelocity = Math.abs(follower.getVelocity().dot(heading));
                    previousTimeNano = System.nanoTime();
                    stopping = true;
                    follower.setTeleOpDrive(0,0,0,true);
                }
            } else {
                // 本帧沿横移方向的速率（英寸每秒）
                double currentVelocity = Math.abs(follower.getVelocity().dot(heading));
                accelerations.add((currentVelocity - previousVelocity) / ((System.nanoTime() - previousTimeNano) / Math.pow(10.0, 9)));
                previousVelocity = currentVelocity;
                previousTimeNano = System.nanoTime();
                if (currentVelocity < follower.getConstraints().getVelocityConstraint()) {
                    end = true;
                }
            }
        } else {
            // 滑行阶段各帧加速度的平均值（in/s²）
            double average = 0;
            for (double acceleration : accelerations) {
                average += acceleration;
            }
            average /= accelerations.size();

            telemetryM.debug("Lateral Zero Power Acceleration (Deceleration): " + average);
            telemetryM.debug("\n");
            telemetryM.debug("Press A to set the Lateral Zero Power Acceleration temporarily (while robot remains on).");
            telemetryM.update(telemetry);

            if (gamepad1.aWasPressed()) {
                follower.getConstants().setLateralZeroPowerAcceleration(average);
                // 本次临时采用的横移减速度记录
                String message = "Lateral Zero Power Acceleration: " + average;
                changes.add(message);
            }
        }
    }
}

/**
 * 预测制动测试。交替前后行驶，用多组制动初速和实际停止距离拟合二次关系。
 *
 * This is the Predictive Braking Tuner. It runs the robot forward and backward at various power
 * levels, recording the robot’s velocity and position immediately before braking. The motors are
 * then set to a reverse power, which represents the fastest theoretical braking the robot
 * can achieve. Once the robot comes to a complete stop, the tuner measures the stopping distance.
 * Using the collected data, it generates a velocity-vs-stopping-distance graph and fits a
 * quadratic curve to model the braking behavior.
 *
 * @author Ashay Sarda - 19745 Turtle Walkers
 * @author Jacob Ophoven - 18535 Frozen Code
 * @version 1.0, 12/26/2025
 */
class PredictiveBrakingTuner extends OpMode {
    // 每轮的驱动功率上限，重复值用于在相同设置下再测一次
    private static final double[] TEST_POWERS =
            {1, 1, 1, 0.9, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2};
    // 相对行驶方向的反向制动指令
    private static final double BRAKING_POWER = -0.2;

    // 每轮施加驱动后等待测速的毫秒数
    private static final int DRIVE_TIME_MS = 1000;

    /** 一次试验依次经历加速、制动、采样和汇总 */
    private enum State {
        // 下发本轮行驶指令
        START_MOVE,
        // 等待速度建立后保存制动起点
        WAIT_DRIVE_TIME,
        // 切换为反向功率
        APPLY_BRAKE,
        // 持续采样直到原方向速度不再为正
        WAIT_BRAKE_TIME,
        // 保存本轮初速和制动距离
        RECORD,
        // 结束运动并展示拟合系数
        DONE
    }

    /** 制动期间某一帧的时间、位姿和速率。 */
    private static class BrakeRecord {
        // 相对本轮制动起点的毫秒数
        double timeMs;
        // 当前采样位置与车身航向
        Pose pose;
        // 当前速度向量的长度
        double velocity;

        /** 将同一帧的三个读数关联，供复盘制动过程。 */
        BrakeRecord(double timeMs, Pose pose, double velocity) {
            this.timeMs = timeMs;
            this.pose = pose;
            this.velocity = velocity;
        }
    }

    // 当前制动试验所处的阶段
    private State state = State.START_MOVE;

    // 分别统计驱动时长与制动时长
    private final ElapsedTime timer = new ElapsedTime();

    // 当前使用的测试功率下标，奇偶性决定运动方向
    private int iteration = 0;

    // 施加制动前的场地位置向量
    private Vector startPosition;
    // 切换制动前测得的初速（英寸每秒）
    private double measuredVelocity;

    // 每个样本保存初速和停止距离，供最终拟合
    private final List<double[]> velocityToBrakingDistance = new ArrayList<>();
    // 保存制动期间逐帧采样，供显示详细过程
    private final List<BrakeRecord> brakeData = new ArrayList<>();

    /** 跟随器由菜单准备，当前子程序无额外硬件初始化。 */
    @Override
    public void init() {}

    /** 说明测试流程并绘制启动前位置。 */
    @Override
    public void init_loop() {
        telemetryM.debug("The robot will move forwards and backwards starting at max speed and slowing down.");
        telemetryM.debug("Make sure you have enough room. Leave at least 4-5 feet.");
        telemetryM.debug("After stopping, kFriction and kBraking will be displayed.");
        telemetryM.debug("Make sure to turn the timer off.");
        telemetryM.debug("Press B on game pad 1 to stop.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 重置计时器并进入可直接下发底盘指令的模式。 */
    @Override
    public void start() {
        timer.reset();
        follower.update();
        follower.startTeleOpDrive(true);
    }

    /** 按状态切换驱动与制动，B 可中止。收齐样本后拟合初速到距离的关系。 */
    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        follower.update();

        if (gamepad1.b) {
            stopRobot();
            requestOpModeStop();
            return;
        }

        // 偶数轮向前，奇数轮反向，交替使用同一片场地
        double direction = (iteration % 2 == 0) ? 1 : -1;

        switch (state) {
            case START_MOVE: {
                if (iteration >= TEST_POWERS.length) {
                    state = State.DONE;
                    break;
                }

                // 本轮对应的功率上限
                double currentPower = TEST_POWERS[iteration];
                follower.setMaxPower(currentPower);
                follower.setTeleOpDrive(direction, 0, 0, true);

                timer.reset();
                state = State.WAIT_DRIVE_TIME;
                break;
            }

            case WAIT_DRIVE_TIME: {
                if (timer.milliseconds() >= DRIVE_TIME_MS) {
                    measuredVelocity = follower.getVelocity().getMagnitude();
                    startPosition = follower.getPose().getAsVector();
                    state = State.APPLY_BRAKE;
                }
                break;
            }

            case APPLY_BRAKE: {
                follower.setTeleOpDrive(BRAKING_POWER * direction, 0, 0, true);

                timer.reset();
                state = State.WAIT_BRAKE_TIME;
                break;
            }

            case WAIT_BRAKE_TIME: {
                // 开始施加制动后的毫秒数
                double t = timer.milliseconds();
                // 当前位姿与速度配对保存
                Pose currentPose = follower.getPose();
                // 速率用于记录，停止判断另取沿运动方向的有符号投影
                double currentVelocity = follower.getVelocity().getMagnitude();

                brakeData.add(new BrakeRecord(t, currentPose, currentVelocity));

                if (follower.getVelocity().dot(new Vector(direction,
                        follower.getHeading())) <= 0) {
                    state = State.RECORD;
                }
                break;
            }

            case RECORD: {
                // 原方向速度过零时的位置
                Vector endPosition = follower.getPose().getAsVector();
                // 起点到停止点的直线距离，单位为英寸
                double brakingDistance = endPosition.minus(startPosition).getMagnitude();

                velocityToBrakingDistance.add(new double[]{measuredVelocity, brakingDistance});

                telemetryM.debug("Test " + iteration,
                        String.format("v=%.3f  d=%.3f", measuredVelocity,
                                brakingDistance));
                telemetryM.update(telemetry);

                iteration++;
                state = State.START_MOVE;

                break;
            }

            case DONE: {
                stopRobot();

                // 拟合得到的一次项和二次项系数
                double[] coefficients = quadraticFit(velocityToBrakingDistance);

                telemetryM.debug("Tuning Complete");
                telemetryM.debug("Braking Profile:");
                telemetryM.debug("kQuadratic", coefficients[1]);
                telemetryM.debug("kLinear", coefficients[0]);
                telemetryM.update(telemetry);
                telemetryM.debug("Tuning Complete");
                telemetryM.debug("Braking Profile:");
                telemetryM.debug("kQuadraticFriction", coefficients[1]);
                telemetryM.debug("kLinearBraking", coefficients[0]);
                // 逐帧查看制动过程中的时间和速度
                for (BrakeRecord record : brakeData) {
                    // 取出同一帧的位置分量供格式化
                    Pose p = record.pose;
                    telemetryM.debug(String.format("t=%.0f ms, x=%.2f, y=%.2f, θ=%.2f, v=%.2f",
                            record.timeMs, p.getX(), p.getY(),
                            p.getHeading(),
                            record.velocity));
                }
                telemetryM.update();
                break;
            }
        }
    }
}

/**
 * 只启用平移修正，观察直线往返时对位置偏差的响应。
 *
 * This is the Translational PIDF Tuner OpMode. It will keep the robot in place.
 * The user should push the robot laterally to test the PIDF and adjust the PIDF values accordingly.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/12/2024
 */
class TranslationalTuner extends OpMode {
    // 平移测试每个单程的参考长度（英寸）
    public static double DISTANCE = 40;
    // 记录当前往返方向，用于决定下一段路线
    private boolean forward = true;

    // 从参考起点驶向另一端的平移测试路线
    private Path forwards;
    // 从另一端回到起始位置的路线
    private Path backwards;

    /** 为平移测试设置统一的场地参考点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 启动前显示平移测试说明并预览当前位置。
     * This initializes the Follower and creates the forward and backward Paths.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("This will activate the translational PIDF(s)");
        telemetryM.debug("The robot will try to stay in place while you push it laterally.");
        telemetryM.debug("You can adjust the PIDF values to tune the robot's translational PIDF(s).");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 关闭其他 PIDF，仅启用平移环，构建两个方向的直线并先走去程。 */
    @Override
    public void start() {
        follower.deactivateAllPIDFs();
        follower.activateTranslational();
        forwards = new Path(new BezierLine(new Pose(72,72), new Pose(DISTANCE + 72,72)));
        forwards.setConstantHeadingInterpolation(0);
        backwards = new Path(new BezierLine(new Pose(DISTANCE + 72,72), new Pose(72,72)));
        backwards.setConstantHeadingInterpolation(0);
        follower.followPath(forwards);
    }

    /**
     * 持续刷新平移测试轨迹，跟随器空闲时切换到相反方向。
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to the Telemetry
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();

        if (!follower.isBusy()) {
            if (forward) {
                forward = false;
                follower.followPath(backwards);
            } else {
                forward = true;
                follower.followPath(forwards);
            }
        }

        telemetryM.debug("Push the robot laterally to test the Translational PIDF(s).");
        telemetryM.addData("Zero Line", 0);
        telemetryM.addData("Error X", follower.errorCalculator.getTranslationalError().getXComponent());
        telemetryM.addData("Error Y", follower.errorCalculator.getTranslationalError().getYComponent());
        telemetryM.update(telemetry);
    }
}

/**
 * 单独检查航向控制，在两段恒定朝向的路线间切换。
 *
 * This is the Heading PIDF Tuner OpMode. It will keep the robot in place.
 * The user should try to turn the robot to test the PIDF and adjust the PIDF values accordingly.
 * It will try to keep the robot at a constant heading while the user tries to turn it.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/12/2024
 */
class HeadingTuner extends OpMode {
    // 航向测试每个单程的参考长度（英寸）
    public static double DISTANCE = 40;
    // 记录当前往返方向，用于决定下一段路线
    private boolean forward = true;

    // 从参考起点驶向另一端的航向测试路线
    private Path forwards;
    // 从另一端回到起始位置的路线
    private Path backwards;

    /** 为航向测试设置统一的场地参考点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 启动前显示航向测试说明并预览当前位置。
     *
     * This initializes the Follower and creates the forward and backward Paths. Additionally, this
     * initializes the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("This will activate the heading PIDF(s).");
        telemetryM.debug("The robot will try to stay at a constant heading while you try to turn it.");
        telemetryM.debug("You can adjust the PIDF values to tune the robot's heading PIDF(s).");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 仅启用航向环，去程与返程都要求零弧度朝向。 */
    @Override
    public void start() {
        follower.deactivateAllPIDFs();
        follower.activateHeading();
        forwards = new Path(new BezierLine(new Pose(72,72), new Pose(DISTANCE + 72,72)));
        forwards.setConstantHeadingInterpolation(0);
        backwards = new Path(new BezierLine(new Pose(DISTANCE + 72,72), new Pose(72,72)));
        backwards.setConstantHeadingInterpolation(0);
        follower.followPath(forwards);
    }

    /**
     * 持续刷新航向测试轨迹，跟随器空闲时切换到相反方向。
     *
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the Panels.
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();

        if (!follower.isBusy()) {
            if (forward) {
                forward = false;
                follower.followPath(backwards);
            } else {
                forward = true;
                follower.followPath(forwards);
            }
        }

        telemetryM.debug("Turn the robot manually to test the Heading PIDF(s).");
        telemetryM.addData("Zero Line", 0);
        telemetryM.addData("Error", follower.errorCalculator.getHeadingError());
        telemetryM.update(telemetry);
    }
}

/**
 * 单独观察沿路径的驱动控制和终点减速。
 *
 * This is the Drive PIDF Tuner OpMode. It will run the robot in a straight line going forward and back.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/12/2024
 */
class DriveTuner extends OpMode {
    // 驱动测试每个单程的参考长度（英寸）
    public static double DISTANCE = 40;
    // 记录当前往返方向，用于决定下一段路线
    private boolean forward = true;

    // 从参考起点驶向另一端的驱动测试路线
    private PathChain forwards;
    // 从另一端回到起始位置的路线
    private PathChain backwards;

    /** 为驱动测试设置统一的场地参考点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 启动前显示驱动测试说明并预览当前位置。
     *
     * This initializes the Follower and creates the forward and backward Paths. Additionally, this
     * initializes the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("This will run the robot in a straight line going " + DISTANCE + "inches forward.");
        telemetryM.debug("The robot will go forward and backward continuously along the path.");
        telemetryM.debug("Make sure you have enough room.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 仅启用驱动环，用全局减速设置生成正反两条路径链。 */
    @Override
    public void start() {
        follower.deactivateAllPIDFs();
        follower.activateDrive();

        forwards = follower.pathBuilder()
                .setGlobalDeceleration()
                .addPath(new BezierLine(new Pose(72,72), new Pose(DISTANCE + 72,72)))
                .setConstantHeadingInterpolation(0)
                .build();

        backwards = follower.pathBuilder()
                .setGlobalDeceleration()
                .addPath(new BezierLine(new Pose(DISTANCE + 72,72), new Pose(72,72)))
                .setConstantHeadingInterpolation(0)
                .build();

        follower.followPath(forwards);
    }

    /**
     * 持续刷新驱动测试轨迹，跟随器空闲时切换到相反方向。
     *
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the Panels.
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();

        if (!follower.isBusy()) {
            if (forward) {
                forward = false;
                follower.followPath(backwards);
            } else {
                forward = true;
                follower.followPath(forwards);
            }
        }

        telemetryM.debug("Driving forward?: " + forward);
        telemetryM.addData("Zero Line", 0);
        telemetryM.addData("Error", follower.errorCalculator.getDriveErrors()[1]);
        telemetryM.update(telemetry);
    }
}

/**
 * 直线综合测试。让所有闭环共同工作，检查往返重复性。
 *
 * This is the Line Test Tuner OpMode. It will drive the robot forward and back
 * The user should push the robot laterally and angular to test out the drive, heading, and translational PIDFs.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/12/2024
 */
class Line extends OpMode {
    // 直线测试每个单程的参考长度（英寸）
    public static double DISTANCE = 40;
    // 记录当前往返方向，用于决定下一段路线
    private boolean forward = true;

    // 从参考起点驶向另一端的直线测试路线
    private Path forwards;
    // 从另一端回到起始位置的路线
    private Path backwards;

    /** 为直线测试设置统一的场地参考点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 启动前显示直线测试说明并预览当前位置。
     * This initializes the Follower and creates the forward and backward Paths.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("This will activate all the PIDF(s)");
        telemetryM.debug("The robot will go forward and backward continuously along the path while correcting.");
        telemetryM.debug("You can adjust the PIDF values to tune the robot's drive PIDF(s).");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 开启全部 PIDF，以相同朝向构建并启动往返直线。 */
    @Override
    public void start() {
        follower.activateAllPIDFs();
        forwards = new Path(new BezierLine(new Pose(72,72), new Pose(DISTANCE + 72,72)));
        forwards.setConstantHeadingInterpolation(0);
        backwards = new Path(new BezierLine(new Pose(DISTANCE + 72,72), new Pose(72,72)));
        backwards.setConstantHeadingInterpolation(0);
        follower.followPath(forwards);
    }

    /**
     * 持续刷新直线测试轨迹，跟随器空闲时切换到相反方向。
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to the Telemetry
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();

        if (!follower.isBusy()) {
            if (forward) {
                forward = false;
                follower.followPath(backwards);
            } else {
                forward = true;
                follower.followPath(forwards);
            }
        }

        telemetryM.debug("Driving Forward?: " + forward);
        telemetryM.update(telemetry);
    }
}

/**
 * 向心修正测试。反复走同一条弯道，观察实际轨迹是否向外甩或向内偏。
 *
 * This is the Centripetal Tuner OpMode. It runs the robot in a specified distance
 * forward and to the left. On reaching the end of the forward Path, the robot runs the backward
 * Path the same distance back to the start. Rinse and repeat! This is good for testing a variety
 * of Vectors, like the drive Vector, the translational Vector, the heading Vector, and the
 * centripetal Vector.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/13/2024
 */
class CentripetalTuner extends OpMode {
    // 弯道控制点相对起点的坐标偏移（英寸）
    public static double DISTANCE = 20;
    // 记录当前往返方向，用于决定下一段路线
    private boolean forward = true;

    // 从参考起点驶向另一端的向心测试路线
    private Path forwards;
    // 从另一端回到起始位置的路线
    private Path backwards;

    /** 为向心测试设置统一的场地参考点。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 启动前显示向心测试说明并预览当前位置。
     *
     * This initializes the Follower and creates the forward and backward Paths.
     * Additionally, this initializes the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("This will run the robot in a curve going " + DISTANCE + " inches to the left and the same number of inches forward.");
        telemetryM.debug("The robot will go continuously along the path.");
        telemetryM.debug("Make sure you have enough room.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 创建互为反向的曲线，为返程设置反向切线航向，先执行去程。 */
    @Override
    public void start() {
        follower.activateAllPIDFs();
        forwards = new Path(new BezierCurve(new Pose(72,72), new Pose(Math.abs(DISTANCE) + 72,72), new Pose(Math.abs(DISTANCE) + 72,DISTANCE + 72)));
        backwards = new Path(new BezierCurve(new Pose(Math.abs(DISTANCE) + 72,DISTANCE + 72), new Pose(Math.abs(DISTANCE) + 72,72), new Pose(72,72)));

        backwards.setTangentHeadingInterpolation();
        backwards.reverseHeadingInterpolation();

        follower.followPath(forwards);
    }

    /**
     * 持续刷新向心测试轨迹，跟随器空闲时切换到相反方向。
     *
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the Panels.
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();
        if (!follower.isBusy()) {
            if (forward) {
                forward = false;
                follower.followPath(backwards);
            } else {
                forward = true;
                follower.followPath(forwards);
            }
        }

        telemetryM.debug("Driving away from the origin along the curve?: " + forward);
        telemetryM.update(telemetry);
    }
}

/**
 * 三角路线综合测试，连续观察转角处的路径衔接及航向变化。
 *
 * This is the Triangle autonomous OpMode.
 * It runs the robot in a triangle, with the starting point being the bottom-middle point.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @author Samarth Mahapatra - 1002 CircuitRunners Robotics Surge
 * @version 1.0, 12/30/2024
 */
class Triangle extends OpMode {

    // 第一个顶点，同时也是闭环路线终点
    private final Pose startPose = new Pose(72, 72, Math.toRadians(0));
    // 第二个顶点及要求的到达航向
    private final Pose interPose = new Pose(24 + 72, -24 + 72, Math.toRadians(90));
    // 最后一条回程直线的出发点
    private final Pose endPose = new Pose(24 + 72, 24 + 72, Math.toRadians(45));

    // 按顶点顺序连接的三段直线路径链
    private PathChain triangle;

    /**
     * 刷新轨迹，到达路径参数末端后再次提交三角路线。
     *
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the Panels.
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();

        if (follower.atParametricEnd()) {
            follower.followPath(triangle, true);
        }
    }

    /** 把初始位置放在图中的参考中心。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /** 显示三角路线说明并刷新启动前车位。 */
    @Override
    public void init_loop() {
        telemetryM.debug("This will run in a roughly triangular shape, starting on the bottom-middle point.");
        telemetryM.debug("So, make sure you have enough space to the left, front, and right to run the OpMode.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    // 使用三个顶点构建闭合路线，每条边单独线性插值航向。
    /** Creates the PathChain for the "triangle".*/
    @Override
    public void start() {
        follower.setStartingPose(startPose);

        triangle = follower.pathBuilder()
                .addPath(new BezierLine(startPose, interPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), interPose.getHeading())
                .addPath(new BezierLine(interPose, endPose))
                .setLinearHeadingInterpolation(interPose.getHeading(), endPose.getHeading())
                .addPath(new BezierLine(endPose, startPose))
                .setLinearHeadingInterpolation(endPose.getHeading(), startPose.getHeading())
                .build();

        follower.followPath(triangle);
    }
}

/**
 * 圆形路线测试。用四段曲线近似一圈，要求行驶中车头持续指向圆心。
 *
 * This is the Circle autonomous OpMode. It runs the robot in a PathChain that's actually not quite
 * a circle, but some Bezier curves that have control points set essentially in a square. However,
 * it turns enough to tune your centripetal force correction and some of your heading. Some lag in
 * heading is to be expected.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/12/2024
 */
class Circle extends OpMode {
    // 轨迹参考半径（英寸），同时决定圆心偏移
    public static double RADIUS = 10;
    // 顺序连接四个象限的闭合路径链
    private PathChain circle;

    /** 以同一圆心配置四段朝向插值并开始绕行。 */
    public void start() {
        circle = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(72, 72), new Pose(RADIUS + 72, 72), new Pose(RADIUS + 72, RADIUS + 72)))
                .setHeadingInterpolation(HeadingInterpolator.facingPoint(72, RADIUS + 72))
                .addPath(new BezierCurve(new Pose(RADIUS + 72, RADIUS + 72), new Pose(RADIUS + 72, (2 * RADIUS) + 72), new Pose(72, (2 * RADIUS) + 72)))
                .setHeadingInterpolation(HeadingInterpolator.facingPoint(72, RADIUS + 72))
                .addPath(new BezierCurve(new Pose(72, (2 * RADIUS) + 72), new Pose(-RADIUS + 72, (2 * RADIUS) + 72), new Pose(-RADIUS + 72, RADIUS + 72)))
                .setHeadingInterpolation(HeadingInterpolator.facingPoint(72, RADIUS + 72))
                .addPath(new BezierCurve(new Pose(-RADIUS + 72, RADIUS + 72), new Pose(-RADIUS + 72, 72), new Pose(72, 72)))
                .setHeadingInterpolation(HeadingInterpolator.facingPoint(72, RADIUS + 72))
                .build();
        follower.followPath(circle);
    }

    /** 显示圆形测试操作说明及当前位置。 */
    @Override
    public void init_loop() {
        telemetryM.debug("This will run in a roughly circular shape of radius " + RADIUS + ", starting on the right-most edge. ");
        telemetryM.debug("So, make sure you have enough space to the left, front, and back to run the OpMode.");
        telemetryM.debug("It will also continuously face the center of the circle to test your heading and centripetal correction.");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 设定圆周上的初始位置。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72, 72));
    }

    /**
     * 更新车身与轨迹，到参数末端后重新开始下一圈。
     *
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the FTC Dashboard.
     */
    @Override
    public void loop() {
        follower.update();
        drawCurrentAndHistory();

        if (follower.atParametricEnd()) {
            follower.followPath(circle);
        }
    }
}

/**
 * 舵轮模拟编码器量程测试，仅适用于接有对应模拟输入的底盘。
 *
 * Tuning OpMode to get the min and max encoder values for swerve pods
 * @author Kabir Goyal
 */
class AnalogMinMaxTuner extends OpMode {
    //populate the below with your names for the servos and encoders
    // 前左、前右、后左、后右四个模拟输入的配置名
    public String[] encoderNames = {"leftFrontEncoder", "rightFrontEncoder", "leftBackEncoder", "rightBackEncoder"};
    // 按名称数组顺序绑定的模拟编码器
    public AnalogInput[] encoders = new AnalogInput[encoderNames.length];
    // 各通道从开始采样起出现的最低电压
    public double[] minVoltages = new double[encoderNames.length];
    // 各通道历史最高电压
    public double[] maxVoltages = new double[encoderNames.length];

    // 每帧读取前需手动清缓存的 Hub 列表
    public List<LynxModule> lynxModules; //js to improve loop times a bit yk

    /** 设备准备已在 init 完成，启动时不另发运动指令。 */
    public void start() {
    }

    /** 提示启动后缓慢转动各舵轮模块，覆盖完整量程。 */
    @Override
    public void init_loop() {
        telemetryM.debug("Press START. Then, Spin each pod slowly for 4 to 5 full rotations.\n" +
                "The OpMode will keep track of the min and max voltages seen so far and print them to telemetry.");
        telemetryM.update(telemetry);
    }

    /** 设置手动批量缓存，绑定各编码器并初始化最小值。 */
    @Override
    public void init() {
        lynxModules = hardwareMap.getAll(LynxModule.class);
        // 各个 Hub 使用一致的批量读取方式
        for (LynxModule hub : lynxModules) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        for (int i = 0; i < encoders.length; i++)  {
            encoders[i] = hardwareMap.get(AnalogInput.class, encoderNames[i]);
            minVoltages[i] = 5; //bigger value than should ever be read
        }
    }

    /**
     * 清空上一帧缓存，按通道更新电压上下界并显示。
     *
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the FTC Dashboard.
     */
    @Override
    public void loop() {
        // 先让每个 Hub 的本帧读数可重新采集
        for (LynxModule hub : lynxModules) {
            hub.clearBulkCache();
        }

        telemetryM.debug("Spin each pod slowly for 4 to 5 full rotations.\n" +
                "The OpMode will keep track of the min and max voltages seen so far and print them to telemetry.\n\n");

        for (int i = 0; i < encoders.length; i++) {
            // 当前通道本次采到的电压（伏）
            double currentVoltage = encoders[i].getVoltage();
            minVoltages[i] = Math.min(minVoltages[i], currentVoltage);
            maxVoltages[i] = Math.max(maxVoltages[i], currentVoltage);
            telemetryM.addData(encoderNames[i] + "min value:", minVoltages[i]);
            telemetryM.addData(encoderNames[i] + "max value:", maxVoltages[i]);
            telemetryM.addLine("");
        }

        telemetryM.update();
    }
}

/**
 * 舵轮零位检查。给出固定前进输入，观察各模块是否指向一致。
 *
 * This is the SwerveOffsetsTest
 * You should use this to check how good your swerve angle offsets are and if your motor directions are correct
 * @author Kabir Goyal
 *
 */
class SwerveOffsetsTest extends OpMode {
    // 是否显示底盘内部调试数据
    boolean debugStringEnabled = false;

    /** 初始化舵轮零位检查入口。 */
    @Override
    public void init() {}

    /**
     * 显示检查说明并允许按 A 切换额外调试输出。
     * This initializes the PoseUpdater, the drive motors, and the Panels telemetry.
     */
    @Override
    public void init_loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }


        telemetryM.debug("This OpMode will run all four swerve pods in the direction they think is forward"
                + "\nensure your bot is not on the ground while running");
        telemetryM.debug("Drivetrain debug string " + (((debugStringEnabled) ? "enabled" : "disabled")) +
                " (press gamepad a to toggle)");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 切换到底盘手动指令模式并更新跟随器。 */
    @Override
    public void start() {
        follower.startTeleopDrive();
        follower.update();
    }

    /**
     * 持续给出前向输入，刷新位置历史与可选调试信息。
     *
     * This updates the robot's pose estimate, the simple drive, and updates the
     * Panels telemetry with the robot's position as well as draws the robot's position.
     */
    @Override
    public void loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }

        follower.setTeleOpDrive(0.25, 0, 0, true);
        follower.update();

        if (debugStringEnabled) {
            telemetryM.debug("Drivetrain Debug String:\n" +
                    follower.getDrivetrain().debugString());
        }
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}

/**
 * 舵轮转向检查。给出固定旋转输入，观察模块方向与电机配合。
 *
 * This is the SwerveTurnTest
 * You should use this to check your encoder directions and x/y pod offsets
 * @author Kabir Goyal
 *
 */
class SwerveTurnTest extends OpMode {
    // A 键控制的详细调试开关
    boolean debugStringEnabled = false;

    /** 初始化舵轮旋转检查入口。 */
    @Override
    public void init() {}

    /**
     * 提示核对各舵轮方向并处理 A 键显示切换。
     * This initializes the PoseUpdater, the drive motors, and the Panels telemetry.
     */
    @Override
    public void init_loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }


        telemetryM.debug("This OpMode will run all four swerve pods in their turning direction (perpendicular to the center of the robot) "
                + "\nrun this once off the ground to check servo directions and motor directions before testing on the ground");
        telemetryM.debug("Drivetrain debug string " + (((debugStringEnabled) ? "enabled" : "disabled")) +
                " (press gamepad a to toggle)");
        telemetryM.update(telemetry);
        follower.update();
        drawCurrent();
    }

    /** 启用手动控制并获取第一帧状态。 */
    @Override
    public void start() {
        follower.startTeleopDrive();
        follower.update();
    }

    /**
     * 持续下发旋转输入并显示当前底盘及轨迹信息。
     *
     * This updates the robot's pose estimate, the simple drive, and updates the
     * Panels telemetry with the robot's position as well as draws the robot's position.
     */
    @Override
    public void loop() {
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            debugStringEnabled = !debugStringEnabled;
        }

        follower.setTeleOpDrive(0, 0, 0.25, true);
        follower.update();

        if (debugStringEnabled) {
            telemetryM.debug("Drivetrain Debug String:\n" +
                    follower.getDrivetrain().debugString());
        }
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}

/**
 * 通过原地半圈转动估计里程轮偏移，测试开始前需要按原说明核对定位器的初始偏移。
 *
 * This is the OffsetsTuner OpMode. This tracks the movement of the robot as it turns 180 degrees,
 * and calculates what the robot's strafeX and forwardY offsets should be. Ensure that your strafeX and forwardY offsets
 * are set to 0 before running this OpMode. After running, input the displayed offsets into your localizer constants.
 *
 * @author Havish Sripada - 12808 RevAmped Robotics
 * @author Baron Henderson
 */
class OffsetsTuner extends OpMode {
    /** 设置计算所用的参考坐标并绘制初始位姿。 */
    @Override
    public void init() {
        follower.setStartingPose(new Pose(72,72));
        follower.update();
        drawCurrent();
    }

    /**
     * 提示将两项偏移设零，并说明需旋转半圈。
     * This initializes the PoseUpdater as well as the Panels telemetry.
     */
    @Override
    public void init_loop() {
        telemetryM.debug("Prerequisite: Make sure both your offsets are set to 0 in your localizer constants.");
        telemetryM.debug("Turn your robot " + Math.PI + " radians. Your offsets in inches will be shown on the telemetry.");
        telemetryM.update(telemetry);

        drawCurrent();
    }

    /**
     * 根据半圈后两轴坐标相对参考值的差估算安装偏移，输出英寸值。
     *
     * This updates the robot's pose estimate, and updates the Panels telemetry with the
     * calculated offsets and draws the robot.
     */
    @Override
    public void loop() {
        follower.update();

        telemetryM.debug("Total Angle: " + follower.getTotalHeading());

        telemetryM.debug("The following values are the offsets in inches that should be applied to your localizer.");
        telemetryM.debug("strafeX: " + ((72.0-follower.getPose().getX()) / 2.0));
        telemetryM.debug("forwardY: " + ((72.0-follower.getPose().getY()) / 2.0));
        telemetryM.update(telemetry);

        drawCurrentAndHistory();
    }
}


/**
 * Panel 场地图绘制工具。把位置、路径和历史记录转换成图形，不控制实际底盘。
 *
 * This is the Drawing class. It handles the drawing of stuff on Panels Dashboard, like the robot.
 *
 * @author Lazar - 19234
 * @version 1.1, 5/19/2025
 */
class Drawing {
    // 屏幕上表示机器人轮廓的参考半径，与路径避障尺寸无关
    public static final double ROBOT_RADIUS = 9; // woah
    // 用于收集和提交本帧图形的场地管理器
    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    // 当前位置与参考路径使用的绘图样式
    private static final Style robotLook = new Style(
            "", "#3F51B5", 0.75
    );
    // 历史轨迹使用的另一组线条设置
    private static final Style historyLook = new Style(
            "", "#4CAF50", 0.75
    );

    /**
     * 选用 Pedro Pathing 的场地坐标预设。
     *
     * This prepares Panels Field for using Pedro Offsets
     */
    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    /**
     * 叠加参考路径、最近点期望航向、实际位姿和历史轨迹，最后统一发送。
     *
     * This draws everything that will be used in the Follower's telemetryDebug() method. This takes
     * a Follower as an input, so an instance of the DashbaordDrawingHandler class is not needed.
     *
     * @param follower Pedro Follower instance.
     */
    public static void drawDebug(Follower follower) {
        if (follower.getCurrentPath() != null) {
            drawPath(follower.getCurrentPath(), robotLook);
            // 取路径上离当前车位最近的参考点，显示该处期望方向
            Pose closestPoint = follower.getPointFromPath(follower.getCurrentPath().getClosestPointTValue());
            drawRobot(new Pose(closestPoint.getX(), closestPoint.getY(), follower.getCurrentPath().getHeadingGoal(follower.getCurrentPath().getClosestPointTValue())), robotLook);
        }
        drawPoseHistory(follower.getPoseHistory(), historyLook);
        drawRobot(follower.getPose(), historyLook);

        sendPacket();
    }

    /**
     * 用指定 style 画 pose 对应的车身圆和方向线，跳过无效坐标。
     *
     * This draws a robot at a specified Pose with a specified
     * look. The heading is represented as a line.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.getX()) || Double.isNaN(pose.getY()) || Double.isNaN(pose.getHeading())) {
            return;
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(pose.getX(), pose.getY());
        panelsField.circle(ROBOT_RADIUS);

        // 将航向单位向量放大到车身绘制半径
        Vector v = pose.getHeadingAsUnitVector();
        v.setMagnitude(v.getMagnitude() * ROBOT_RADIUS);
        // 方向短线起点位于半径中部
        double x1 = pose.getX() + v.getXComponent() / 2, y1 = pose.getY() + v.getYComponent() / 2;
        // 方向短线终点落在圆周上
        double x2 = pose.getX() + v.getXComponent(), y2 = pose.getY() + v.getYComponent();

        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * 使用默认车身样式绘制一个位姿。
     *
     * This draws a robot at a specified Pose. The heading is represented as a line.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    /**
     * 读取路径绘图点，处理无效数值后用指定样式绘制。
     *
     * This draws a Path with a specified look.
     *
     * @param path  the Path to draw
     * @param style the parameters used to draw the Path with
     */
    public static void drawPath(Path path, Style style) {
        // Pedro 提供的绘图坐标数组，供后续图形命令读取
        double[][] points = path.getPanelsDrawingPoints();

        for (int i = 0; i < points[0].length; i++) {
            for (int j = 0; j < points.length; j++) {
                if (Double.isNaN(points[j][i])) {
                    points[j][i] = 0;
                }
            }
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(points[0][0], points[0][1]);
        panelsField.line(points[1][0], points[1][1]);
    }

    /**
     * 依次使用同一样式绘制路径链中的各段。
     *
     * This draws all the Paths in a PathChain with a
     * specified look.
     *
     * @param pathChain the PathChain to draw
     * @param style     the parameters used to draw the PathChain with
     */
    public static void drawPath(PathChain pathChain, Style style) {
        for (int i = 0; i < pathChain.size(); i++) {
            drawPath(pathChain.getPath(i), style);
        }
    }

    /**
     * 连接相邻历史位置，按 style 指定的样式绘制实际轨迹。
     *
     * This draws the pose history of the robot.
     *
     * @param poseTracker the PoseHistory to get the pose history from
     * @param style       the parameters used to draw the pose history with
     */
    public static void drawPoseHistory(PoseHistory poseTracker, Style style) {
        panelsField.setStyle(style);

        // 可用于连线的历史点数，最后一个点只作为终点
        int size = poseTracker.getXPositionsArray().length;
        for (int i = 0; i < size - 1; i++) {

            panelsField.moveCursor(poseTracker.getXPositionsArray()[i], poseTracker.getYPositionsArray()[i]);
            panelsField.line(poseTracker.getXPositionsArray()[i + 1], poseTracker.getYPositionsArray()[i + 1]);
        }
    }

    /**
     * 使用默认历史样式绘制位置记录。
     *
     * This draws the pose history of the robot.
     *
     * @param poseTracker the PoseHistory to get the pose history from
     */
    public static void drawPoseHistory(PoseHistory poseTracker) {
        drawPoseHistory(poseTracker, historyLook);
    }

    /**
     * 将此前积累的绘图命令提交到 Panel。
     *
     * This tries to send the current packet to FTControl Panels.
     */
    public static void sendPacket() {
        panelsField.update();
    }
}