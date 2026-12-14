package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathBuilder;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.Position;

/**
 * 扩展双花自动。在两处花朵之后增加 Garden 地面取球，回到第一发射位再停车。
 * 沿用 NewBee 的计时和机构控制，只替换轮数及额外路线。
 *
 * <p>怎么只有几个方法，车却能跑完整场？从类名后面的 extends NewBeeAuto 看起。
 * 按 START 之后，一直在跑父类的 loop()。每次进入取球、返程、停车阶段，父类会调用这里对应的方法。
 * shots 记的是已经结束的发射轮数。第一次开闸送预装球也算一轮。
 *
 * <p>跟着第三轮结束后的动作读一遍
 *   1. 父类关闸、反转，发现已经发了 3 轮，totalShots() 返回 4，还要再取一次。
 *   2. toPickup(3) 从 SHOOT_2 去 GARDEN_PRED。setPickup 的 false 让取花器保持收起。
 *   3. 父类负责驶入、吸取和往复。退出时，path 已有从实际停点退回预备点的那一段。
 *   4. toShoot(3, path) 在后面续上曲线，经 SHOOT_1_PRE 对正，回到 SHOOT_1。
 *   5. 第四轮结束后，toPark() 从 SHOOT_1 绕过蜂巢，停到 PARK。
 *
 * <p>改 Garden 落点去 Position，改中途绕行的形状看这里的 BezierCurve 控制点。
 * 控制点用来拉弯路线，机器人通常不会经过它们。改动后先在 Visualizer 看车身能否通过。
 * 注意 AutoTest 只跑父类的双花路线，不能用它判断新增的 Garden 段是否正确。
 */
@Autonomous(name = "FurtherNewBeeAuto", group = "Auto")
public class FurtherNewBeeAuto extends NewBeeAuto {
    /** 返回包含预装球、两处花朵和 Garden 在内的四轮发射次数。 */
    @Override
    protected int totalShots() {
        return 4;
    }

    /**
     * shots 为已完成轮数。
     * 前两轮沿用双花路线，第三轮后保持取花器收起并前往 Garden。
     */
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

    /**
     * 在退回预备点的 path 后追加返程。
     * 第三次取球后经 SHOOT_1_PRE 对正，再直行至 SHOOT_1。
     */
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

    /** 从第一发射位沿曲线绕过蜂巢到达 PARK，途中插值到停车航向。 */
    @Override
    protected void toPark() {
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierCurve(Position.SHOOT_1, new Pose(56, 29), new Pose(12, 19),
                        new Pose(23, 82), Position.PARK))
                .setLinearHeadingInterpolation(Position.SHOOT_1.getHeading(), Position.PARK.getHeading())
                .build(), 0.75, false);
    }
}
