package org.firstinspires.ftc.teamcode.Test;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.Formal.NewBeeAuto;

@Autonomous(name = "Auto Test", group = "Test")
public class AutoTest extends NewBeeAuto {
    public AutoTest() {
        super(true);
    }

    @Override
    protected void reportPath() {
        super.reportPath();
        telemetry.addData("Follower", follower.isBusy() ? "BUSY" : "IDLE");
        telemetry.addData("Path index / t", "%.0f / %.3f",
                follower.getCurrentPathNumber(), follower.getCurrentTValue());
    }
}
