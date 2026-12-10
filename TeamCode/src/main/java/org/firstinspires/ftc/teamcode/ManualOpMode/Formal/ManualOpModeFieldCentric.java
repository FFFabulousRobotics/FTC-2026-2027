package org.firstinspires.ftc.teamcode.ManualOpMode.Formal;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "ManualOpMOde Field Centric", group = "Manual")
public class ManualOpModeFieldCentric extends ManualOpModeRobotCentric {
    @Override
    protected boolean isFieldCentric() {
        return true;
    }
}
