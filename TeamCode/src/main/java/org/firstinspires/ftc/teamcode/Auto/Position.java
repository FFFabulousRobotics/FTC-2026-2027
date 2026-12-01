package org.firstinspires.ftc.teamcode.Auto;


import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;


public class Position {
    // 所有 Pedro Pose 均为弧度；工厂在这里转换原有的实测角度。
    private static final PoseFactory P = PoseFactory.degrees();
    public static Pose START_POSE_1 = P.of(0, 0, 0);
    public static Pose START_POSE_2 = P.of(118.18, 48.09, -92.48);
    public static Pose SHOOT_POSE_1 = P.of(47.72, 1.71, -0.53);
    public static Pose SHOOT_POSE_2 = P.of(68.4, 3.20, -0.11);
    public static Pose GARDEN = P.of(-0.56, 52.07, 174.40);
    public static Pose FLOWER;
    public static Pose PARK = P.of(95.6, 46.85, -94.17);
    public static double MIDDLE = ( 47.72 + 68.4 ) / 2.0;
}
