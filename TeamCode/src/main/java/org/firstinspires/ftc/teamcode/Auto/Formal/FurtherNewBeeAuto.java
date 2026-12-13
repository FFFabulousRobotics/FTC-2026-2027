package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathBuilder;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.Position;

@Autonomous(name = "FurtherNewBeeAuto", group = "Auto")
public class FurtherNewBeeAuto extends NewBeeAuto {
    @Override
    protected int totalShots() {
        return 4;
    }

    @Override
    protected void toPickup(int shots) {
        if (shots < 3) {
            super.toPickup(shots);
            return;
        }
        // Garden 只开吸取和传送，取花舵机保持收起。
        setPickup(Position.GARDEN_PRED, Position.GARDEN_INTAKING, false);
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierCurve(Position.SHOOT_2, new Pose(60, 110), new Pose(9, 137),
                        new Pose(34, 57), new Pose(8.75, 26), Position.GARDEN_PRED))
                .setConstantHeadingInterpolation(Position.GARDEN_PRED.getHeading())
                .build(), 0.75, true);
    }

    @Override
    protected void toShoot(int shots, PathBuilder path) {
        if (shots < 3) {
            super.toShoot(shots, path);
            return;
        }
        path.addPath(new BezierCurve(Position.GARDEN_PRED, new Pose(27, 25), new Pose(56, 32), Position.SHOOT_1_PRE))
                .setHeadingInterpolation(HeadingInterpolator.reversedLinear(
                        Position.GARDEN_PRED.getHeading(), Position.SHOOT_1_PRE.getHeading()))
                .addParametricCallback(0, () -> follower.setMaxPower(0.7))
                .addPath(new BezierLine(Position.SHOOT_1_PRE, Position.SHOOT_1))
                .setConstantHeadingInterpolation(Position.SHOOT_1.getHeading());
        follower.followPath(path.build(), 0.45, true);
    }

    @Override
    protected void toPark() {
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierCurve(Position.SHOOT_1, new Pose(56, 29), new Pose(12, 19),
                        new Pose(23, 82), Position.PARK))
                .setLinearHeadingInterpolation(Position.SHOOT_1.getHeading(), Position.PARK.getHeading())
                .build(), 0.75, false);
    }
}
