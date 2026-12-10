package org.firstinspires.ftc.teamcode.Auto;


import com.pedropathing.geometry.Pose;


public class Position {
    // 所有 Pedro Pose 均为弧度，实测角度在这里显式转换。
    public static Pose START_POSE_1 = new Pose(0, 0, 0);
    public static Pose START_POSE_2 = new Pose(118.18, 48.09, Math.toRadians(-92.48));
    public static Pose SHOOT_POSE_1 = new Pose(47.72, 1.71, Math.toRadians(-0.53));
    public static Pose SHOOT_POSE_2 = new Pose(68.4, 3.20, Math.toRadians(-0.11));
    public static Pose GARDEN = new Pose(-0.56, 52.07, Math.toRadians(174.40));
    public static Pose FLOWER;
    public static Pose PARK = new Pose(95.6, 46.85, Math.toRadians(-94.17));
    public static double MIDDLE = ( 47.72 + 68.4 ) / 2.0;
}
