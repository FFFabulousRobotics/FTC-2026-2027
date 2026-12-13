package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** START1 发射一次预装球，直接沿 FurtherNewBeeAuto 的 SHOOT1 → PARK 曲线压线。 */
@Autonomous(name = "NewBeePoorAuto", group = "Auto")
public class NewBeePoorAuto extends FurtherNewBeeAuto {
    @Override
    protected int totalShots() {
        return 1;
    }
}
