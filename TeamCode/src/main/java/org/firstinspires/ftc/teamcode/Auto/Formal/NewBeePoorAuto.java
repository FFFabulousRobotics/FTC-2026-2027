package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * 单轮比赛自动。使用第一起点的预装球，完成后直接沿扩展路线停车。
 * 继承 FurtherNewBeeAuto 从 SHOOT_1 出发的停车曲线，省略全部取球行程。
 *
 * <p>这条路线适合先验证最短流程。NewBeeAuto 从 START1 预热、开闸、送球、反转。
 * 父类每次反转结束都会问 totalShots()，这里回答 1，所以第一次就直接调用 toPark()。
 *
 * <p>为什么继承 FurtherNewBeeAuto？它的停车曲线从 SHOOT_1 出发，正好是预装球的发射位。
 * 普通双花版最后停在 SHOOT_2，停车曲线的起点不同。改继承关系时要一起核对起点。
 * 想换终点看 Position.PARK，想改绕行弧度看 FurtherNewBeeAuto.toPark()。那条曲线由两个程序共用。
 *
 * 现场可以分两步检查。先看反转结束后车是否驶向停车区，再看车身到 PARK 时是否压线。
 */
@Autonomous(name = "NewBeePoorAuto", group = "Auto")
public class NewBeePoorAuto extends FurtherNewBeeAuto {
    /** 返回一轮，使公共状态机在首次反转后就选择停车。 */
    @Override
    protected int totalShots() {
        return 1;
    }
}
