package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;

public class ManualIntake {
    private final FlowerTaker flowerTaker = new FlowerTaker();
    private final Gate gate = new Gate();
    private final Intake intake = new Intake();
    private final ElapsedTime timer = new ElapsedTime();
    private double shootWait = TimeConstants.SHOOT_WAIT;

    public void init(HardwareMap hardwareMap) {
        flowerTaker.init(hardwareMap);
        gate.init(hardwareMap);
        intake.init(hardwareMap);
        shootWait = TimeConstants.SHOOT_WAIT;
    }

    // 开闸后锁定本次时长，Panel 修改从下一次发射生效。
    public void setShootWait(double seconds) {
        if (gate.GATE_STATE) return;
        shootWait = Double.isFinite(seconds) && seconds > TimeConstants.SHOOT_FEED_DELAY
                ? seconds : TimeConstants.SHOOT_WAIT;
    }

    public double getShootWait() {
        return shootWait;
    }

    // 返回本次开闸后的秒数，空闲时为 0。
    public double update(Gamepad gamepad) {
        return update(gamepad, false);
    }

    public double update(Gamepad gamepad, boolean continuousIntake) {
        flowerTaker.update();
        if(gamepad.yWasPressed()) flowerTaker.toggle();

        if(!gate.GATE_STATE) {
            if(gamepad.rightTriggerWasPressed()) {
                timer.reset();
                if(continuousIntake) intake.intakeOnly();
                else intake.stop();
                gate.open();
            }
            else if(gamepad.left_trigger_pressed) intake.intake();
            else if(gamepad.left_bumper) intake.kick();
            else if(continuousIntake) intake.intake();
            else intake.stop();
            return 0.0;
        }

        double dt = timer.seconds();
        if(dt >= shootWait) {
            gate.close();
            if(continuousIntake) intake.intake();
            else intake.stop();
        }
        else if(dt >= TimeConstants.SHOOT_FEED_DELAY) {
            intake.feed();
        }
        return dt;
    }

    public void stop() {
        intake.stop();
        gate.close();
        flowerTaker.closetheTaker();
    }
}
