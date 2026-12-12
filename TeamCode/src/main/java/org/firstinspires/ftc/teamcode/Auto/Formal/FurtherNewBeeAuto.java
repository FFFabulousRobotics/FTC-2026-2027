package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.Position;

@Autonomous(name = "FurtherNewBeeAuto", group = "Auto")
public class FurtherNewBeeAuto extends NewBeeAuto {
    private static final Pose SHOOT_1_PRE = new Pose(56, 18, Math.toRadians(90));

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
        go.from(Position.SHOOT_2)
                .curveTo(new Pose(60, 110), new Pose(9, 137), new Pose(34, 57),
                        new Pose(8.75, 26), Position.GARDEN_PRED)
                .follow(0.75);
    }

    @Override
    protected void toShoot(int shots) {
        if (shots < 3) {
            super.toShoot(shots);
            return;
        }
        // 直退到预备点后在场内掉头，对正再倒入 SHOOT1。
        go.from(Position.GARDEN_PRED)
                .curveTo(new Pose(27, 25), new Pose(56, 32), SHOOT_1_PRE)
                .lineTo(Position.SHOOT_1)
                .follow(0.7);
    }

    @Override
    protected void toPark() {
        go.from(Position.SHOOT_1)
                .curveTo(new Pose(56, 29), new Pose(12, 19), new Pose(23, 82), Position.PARK)
                .follow(0.75);
    }
}
