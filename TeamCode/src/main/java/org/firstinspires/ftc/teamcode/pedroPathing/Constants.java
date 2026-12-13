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

public class Constants {
    // 按 AutoTuningCourse.md 的编号替换数字。未测项保留原值。
    public static MecanumConstants mecanumConstants = new MecanumConstants()
            .xVelocity(66.13978)  // [1] Forward Velocity，in/s
            .yVelocity(51.85324)  // [2] Strafe Velocity，in/s
            .leftFrontMotorName("lf").leftRearMotorName("lb")
            .rightFrontMotorName("rf").rightRearMotorName("rb")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE);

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

    public static PathConstraints pathConstraints = new PathConstraints(
            0.99, // [11] 终点 t 阈值
            100,  // [11] 终点修正超时，ms
            1.0,  // [11] brakingStrength
            1.0   // [11] brakingStart，配合全局减速
    );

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
