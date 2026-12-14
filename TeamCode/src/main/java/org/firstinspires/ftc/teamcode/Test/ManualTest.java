package org.firstinspires.ftc.teamcode.Test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ManualOpMode.ManualOpMode;

/**
 * 在 Test 分组中注册正式手动流程的独立入口。
 * 直接继承 ManualOpMode，所有按键、定位与机构更新均跟随正式实现。
 *
 * <p>为什么这个类里没有 loop()？extends 让子类直接使用父类已经写好的方法。
 * 驾驶站通过 TeleOp 注解把它放在 Test 组，启动后调用的仍是 ManualOpMode 的 init、init_loop、loop 和 stop。
 *
 * <p>读代码时从父类 loop 开始。驾驶看 Drive，取球看 ManualIntake，发射看 updateShooter。
 * 这个入口与正式手动目前行为一致，电机和机构也都会工作。以后只想在测试里试一种改法，可以在此覆盖对应方法。
 * 如果直接改父类，两个入口都会改变。
 */
@TeleOp(name = "Manual Test", group = "Test")
public class ManualTest extends ManualOpMode {
}
