package org.firstinspires.ftc.teamcode.Auto.Basic;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/** START2 到 PARK2，车头朝右，向右前方斜移离墙停车。 */
@Configurable
@Autonomous(name = "ShabbyAuto", group = "Auto")
public class ShabbyAuto extends OpMode {
    public static double MAX_POWER = 0.30;
    private Follower follower;
    private PathChain park;
    private Pose lastPose;

    @Override
    public void init() {
        lastPose = null;
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Position.START_POSE_2);
        park = follower.pathBuilder()
                .addPath(new BezierLine(Position.START_POSE_2, Position.PARK_2))
                .setConstantHeadingInterpolation(Position.START_POSE_2.getHeading())
                .build();
    }

    @Override
    public void start() {
        follower.followPath(park, MAX_POWER, false);
    }

    @Override
    public void loop() {
        follower.update();
        lastPose = follower.getPose();
        telemetry.addData("State", follower.isBusy() ? "START2 → PARK2" : "DONE");
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°",
                lastPose.getX(), lastPose.getY(), Math.toDegrees(lastPose.getHeading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.breakFollowing();
        Pinpoint.recordAutoPose(lastPose);
    }
}
