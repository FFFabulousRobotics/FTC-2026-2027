package org.firstinspires.ftc.teamcode.Test.Hardware;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Drive;

/**
 * 底盘单测入口，使用正式手动模式的摇杆映射和四轮修正系数。
 * 单独验证前后、横移和转向响应，不依赖场地定位。
 *
 * <p>只看一个摇杆方向，把另外两项留在零附近。左杆前推看 Forward，向右看 Strafe，右杆横推看 Rotate。
 * 这三项显示的是摇杆输入。Drive.update() 还要把它们合成四轮功率，再乘每个轮子的系数。
 *
 * <p>先分别检查前进、横移和原地转向，再组合操作。输入显示正确但方向不对时，检查 Drive 的轮序和方向。
 * 如果方向正确但直行有偏移，再用 DriveAutoTuner 记录多轮数据。这个测试本身没有读取 Pinpoint。
 */
@TeleOp(name = "Drive Test", group = "Test")
public class DriveTest extends OpMode {

    // 复用正式程序的混控和电机方向
    Drive drive = new Drive();

    /** 绑定四轮电机并清零。 */
    @Override
    public void init() {
        drive.init(hardwareMap);
    }

    /** 转交一号手柄输入，每帧刷新底盘输出和测试提示。 */
    @Override
    public void loop() {
        drive.update(gamepad1);

        telemetry.addData("Forward", "%.2f", -gamepad1.left_stick_y);
        telemetry.addData("Strafe", "%.2f", gamepad1.left_stick_x);
        telemetry.addData("Rotate", "%.2f", gamepad1.right_stick_x);
        telemetry.update();
    }

    /** 退出时将四轮功率归零。 */
    @Override
    public void stop() {
        drive.stop();
    }
}
