package org.firstinspires.ftc.teamcode.ManualOpMode.Static;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** 有头版 Static Manual：摇杆方向始终相对车身，其余控制继承静态模式。 */
@TeleOp(name = "Static Manual Robot Centric", group = "Manual")
public class StaticManualRobotCentric extends StaticManualFieldCentric {
    @Override
    protected boolean isFieldCentric() {
        return false;
    }
}
