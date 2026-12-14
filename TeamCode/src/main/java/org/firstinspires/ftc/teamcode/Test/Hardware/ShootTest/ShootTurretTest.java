package org.firstinspires.ftc.teamcode.Test.Hardware.ShootTest;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Turret;

/**
 * 在曲线测试上增加云台联调，共享同一帧定位、连续吸取和送球逻辑。
 * 继承曲线测试的起点及驾驶流程，仅增加云台初始化和每帧瞄准。
 *
 * <p>先读父类 ShootCurveTest.loop()，再读这里的两个覆盖方法。super.init() 已经准备了底盘、定位和送球机构。
 * 父类每帧查完飞轮速度后会调用这里的 updateAim()，云台使用同一帧刚更新的位置。
 *
 * <p>按 START1 摆车，定位就绪后启动。吸取保持常开，改变车身朝向时同时观察目标角和指令角。
 * 角度有差可能是平滑过程，差值很小也不能证明机械零位正确。
 * 如果想分开定位原因，先跑 TurretTest 看瞄准，再跑 ShootCurveTest 看距离参数。
 */
@TeleOp(name = "Shoot Turret Test", group = "Test")
public class ShootTurretTest extends ShootCurveTest {
    // 负责选框、计算相对方向和更新双舵机的实例
    private final Turret turret = new Turret();

    /** 先初始化曲线测试所需硬件，再绑定云台。 */
    @Override
    public void init() {
        super.init();
        turret.init(hardwareMap);
    }

    /** 使用父类刚刷新的坐标更新瞄准并报告角度。 */
    @Override
    protected void updateAim() {
        // 本帧目标角与滤波后指令角，供比较跟随差异
        Turret.AimResult aim = turret.update();
        telemetry.addData("云台", aim.hasTarget ? "跟踪中" : "目标不可用，回中");
        telemetry.addData("目标角 / 指令角", "%+.2f° / %+.2f°",
                aim.targetTurretAngleDeg, aim.turretAngleDeg);
    }
}
