package org.firstinspires.ftc.teamcode.Test;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auto.Formal.NewBeeAuto;

/**
 * 复用 NewBee 的完整双花路线，只运行底盘和阶段计时，用于核对路径与终点。
 * 通过父类构造参数选择纯路径流程，正式路线改动会在此同步体现。
 *
 * <p>构造器里的 super(true) 是关键。它让父类保留路径和状态机，但跳过实际机构动作。
 * 屏幕上出现 SHOOT 或 COLLECT 时，表示程序正在模拟该阶段的时间。底盘仍会真实行驶和往复。
 *
 * <p>测试时按 START1 摆车，先读 State 确定大段，再看 Path index 和 t 判断走到了哪一小段。
 * t 是当前曲线的参数，0 到 1 描述从头到尾，数值一半不保证走了一半路程。
 * 停车不对先看 Position.PARK。此入口不覆盖 FurtherNewBeeAuto 的 Garden 路线。
 */
@Autonomous(name = "Auto Test", group = "Test")
public class AutoTest extends NewBeeAuto {
    /** 启用 pathOnly，跳过机构初始化、输出及预热。 */
    public AutoTest() {
        super(true);
    }

    /** 在父类状态和坐标后追加忙闲、路径编号与参数 t，便于定位当前路径段。 */
    @Override
    protected void reportPath() {
        super.reportPath();
        telemetry.addData("Follower", follower.isBusy() ? "BUSY" : "IDLE");
        telemetry.addData("Path index / t", "%.0f / %.3f",
                follower.getCurrentPathNumber(), follower.getCurrentTValue());
    }
}
