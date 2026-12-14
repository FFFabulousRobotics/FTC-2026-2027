package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 手动麦克纳姆底盘驱动，将车身坐标系的前进、横移和旋转指令混合成四轮功率。
 * 手柄与调参器共用同一套混控。先乘单轮修正系数，再等比例缩放到总功率上限。
 *
 * <p>从摇杆往下追。左摇杆向前推时 SDK 的 Y 读数为负，所以入口先取相反数。
 * update(gamepad1) → update(forward, strafe, rotate, power) → 四个 setPower。
 * 四轮顺序始终是左前、右前、左后、右后。混控算的是逻辑方向，电机装反的修正放在 init。
 *
 * <p>试着代入一次纯右移。前进和转向都是零，横移为正，四轮混合结果依次为正、负、负、正。
 * 再各乘一个实测系数。如果其中一轮超过满量程，四轮按同一比例缩小，保留原来的方向关系。
 *
 * <p>先用 DriveTest 单独检查三种运动，再用 DriveAutoTuner 复测偏移。
 * setFactors 只影响当前对象。正式自动由 Pedro 的 Constants 创建底盘，改这里不会自动更新它。
 */
public class Drive {
    // 下标 0 至 3 固定对应左前、右前、左后、右后
    private DcMotor[] motor = new DcMotor[4];
    // 按上述轮序排列的实测乘数，1 表示该轮不校正
    private double lf = 1.0873, rf = 1.0503, lb = 0.9356, rb = 0.9268;

    /** 从 hardwareMap 取四台电机，设置开环、零功率刹车及左前和右后反向。 */
    public void init(HardwareMap hardwareMap) {
        motor[0] = hardwareMap.get(DcMotor.class, "lf");
        motor[1] = hardwareMap.get(DcMotor.class, "rf");
        motor[2] = hardwareMap.get(DcMotor.class, "lb");
        motor[3] = hardwareMap.get(DcMotor.class, "rb");

        for(int i = 0; i <= 3; i++) {
            motor[i].setPower(0.0);
            motor[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor[i].setDirection(i == 0 || i == 3 ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
    }

    /** 左摇杆控制前后、横移，右摇杆横轴控制转向。摇杆向上读数为负，前进量取反。 */
    public void update(Gamepad gamepad1) {
        update(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, 1.0);
    }

    /** 仅替换当前实例四轮系数，参数依次为左前、右前、左后、右后。 */
    public void setFactors(double lf, double rf, double lb, double rb) {
        this.lf = lf;
        this.rf = rf;
        this.lb = lb;
        this.rb = rb;
    }

    /**
     * forward 正值向前，strafe 正值向右，rotate 来自右摇杆横轴。
     * power 用于缩放整组输出。
     */
    public void update(double forward, double strafe, double rotate, double power) {
        // 左右两侧旋转项相反，两条对角线横移项相反。四个值都已乘各自轮系数
        double frontLeft = (forward + strafe + rotate) * lf;
        double frontRight = (forward - strafe - rotate) * rf;
        double backLeft = (forward - strafe + rotate) * lb;
        double backRight = (forward + strafe - rotate) * rb;
        // 取四轮绝对值最大者，正反转采用同一个缩放比例
        double max = Math.max(Math.max(Math.abs(frontLeft), Math.abs(frontRight)),
                Math.max(Math.abs(backLeft), Math.abs(backRight)));
        // 仅在混合结果超过 1 时归一化，保留小摇杆量的细微控制
        double scale = power / Math.max(1.0, max);

        motor[0].setPower(frontLeft * scale);
        motor[1].setPower(frontRight * scale);
        motor[2].setPower(backLeft * scale);
        motor[3].setPower(backRight * scale);
    }

    /** 将全部驱动电机置零，保留方向和校正系数。 */
    public void stop() {
        for(int i = 0; i <= 3; i++) {
            motor[i].setPower(0.0);
        }
    }
}
