package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Pinpoint;

/**
 * Pedro Pathing 的底盘、跟随器和路径约束配置。自动与调参程序通过同一个工厂方法创建跟随器。
 * 参数编号对应 AutoTuningCourse.md 的调试项目。速度采用英寸每秒，零功率加速度采用in/s²。
 *
 * <p>Follower 是 Pedro 每帧用定位计算底盘输出的对象。先看文件末尾的 createFollower，再回头看三组参数。
 * mecanumConstants 管电机名、转向和前后横移能力。followerConstants 管跟踪误差、刹车和转弯。
 * pathConstraints 管一条路径接近终点时怎样收尾。Pinpoint 的安装偏移单独放在 Pinpoint.config。
 *
 * <p>创建时还会按前向、横向标定速度重算左前轮向量，所以只改一个速度也会影响组合运动。
 * 排查顺序建议先确认四轮方向，再确认手推时的定位方向，最后按 AutoTuningCourse.md 的编号测各项。
 * 调参界面里看到的结果要核实是否已经写回本文件。改完用 Tuning 的 Line 和 Circle 分别复测直线、转弯。
 */
public class Constants {
    // 按 AutoTuningCourse.md 的编号替换数字。未测项保留原值。
    // 配置四轮硬件名、方向与前向和横向的速度标定
    public static MecanumConstants mecanumConstants = new MecanumConstants()
            .xVelocity(66.13978)  // [1] Forward Velocity，in/s
            .yVelocity(51.85324)  // [2] Strafe Velocity，in/s
            .leftFrontMotorName("lf").leftRearMotorName("lb")
            .rightFrontMotorName("rf").rightRearMotorName("rb")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE);

    // 描述整车惯性、各闭环系数、转弯修正和到点保持力度
    public static FollowerConstants followerConstants = new FollowerConstants()
            .forwardZeroPowerAcceleration(-43.36071)  // [3] 前进，in/s²，负数
            .lateralZeroPowerAcceleration(-77.79216) // [4] 横移，in/s²，负数
            .mass(14.9)                            // [5] 含电池整车质量，kg
            // [6] Translational Tuner，P、I、D、F
            .translationalPIDFCoefficients(new PIDFCoefficients(0.1, 0, 0, 0))
            // [7] Heading Tuner，P、I、D、F
            .headingPIDFCoefficients(new PIDFCoefficients(1.0, 0, 0, 0.01))
            // [8] Drive Tuner，P、I、D、T、F
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.025, 0, 0.00001, 0.6, 0.01))
            .centripetalScaling(0.0005)             // [9] Centripetal Tuner
            .holdPointTranslationalScaling(0.45)    // [10] 到点后保持位置
            .holdPointHeadingScaling(0.35);         // [10] 到点后保持朝向

    // 统一指定路径终点判定和制动相关参数，超时以毫秒计
    public static PathConstraints pathConstraints = new PathConstraints(
            0.99, // [11] 终点 t 阈值
            100,  // [11] 终点修正超时，ms
            1.0,  // [11] brakingStrength
            1.0   // [11] brakingStart，配合全局减速
    );

    /**
     * 清除旧自动终点，按本次速度标定重算左前轮向量，返回已配置 Pinpoint 的新跟随器。
     */
    public static Follower createFollower(HardwareMap hardwareMap) {
        // 新一轮自动或 Pedro 调参开始，之前的自动位姿失效。
        Pinpoint.clearAutoPose();
        // Pedro 2.1.2 的速度设置不会重算轮向量，创建底盘前同步实测速度比。
        mecanumConstants.setFrontLeftVector(new Vector(1,
                Math.atan2(-mecanumConstants.yVelocity, mecanumConstants.xVelocity)));
        return new FollowerBuilder(followerConstants, hardwareMap)
                .mecanumDrivetrain(mecanumConstants)
                .pinpointLocalizer(Pinpoint.config)
                .pathConstraints(pathConstraints)
                .build();
    }
}
