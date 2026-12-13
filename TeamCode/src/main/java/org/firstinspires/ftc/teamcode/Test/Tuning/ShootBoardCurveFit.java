package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;

@Configurable
@TeleOp(name = "Shoot Board Curve Fit", group = "Tuning")
public class ShootBoardCurveFit extends OpMode {
    public static double TARGET_TICKS_S = 1500;
    private static final double MAX_SPEED = 1900;
    private static final double DRIVE_POWER = 0.35;
    private final Pinpoint pinpoint = new Pinpoint();
    private final Drive drive = new Drive();
    private DcMotorEx flywheel, intake, trans;
    private Servo board;
    private double boardPosition;
    private boolean enabled, poseApplied;

    @Override public void init() {
        drive.init(hardwareMap);
        flywheel = Shoot.initFlywheel(hardwareMap);
        intake = hardwareMap.get(DcMotorEx.class, "INTAKE");
        trans = hardwareMap.get(DcMotorEx.class, "TRANS");
        for (DcMotorEx motor : new DcMotorEx[]{intake, trans}) {
            motor.setMotorEnable(); motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        // 拟合期间保持闸门常开、Flower 常关。
        hardwareMap.get(Servo.class, "gate").setPosition(0.3);
        hardwareMap.get(Servo.class, "flowertaker").setPosition(0.6);
        board = hardwareMap.get(Servo.class, "board");
        boardPosition = Board.BOARD_INIT_POSITION;
        board.setPosition(boardPosition);
        pinpoint.init(hardwareMap);
        poseApplied = false;
        telemetry.setMsTransmissionInterval(100);
        updatePosition();
        show();
    }

    private void updatePosition() {
        if (gamepad1.aWasPressed()) poseApplied = false;
        pinpoint.update();
        if (!poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            pinpoint.setPose(Position.START_POSE_1);
            poseApplied = true;
            pinpoint.update();
        }
    }

    @Override public void init_loop() {
        updatePosition();
        show();
    }

    @Override public void loop() {
        updatePosition();
        if (gamepad1.b) { stopAll(); show(); return; }
        drive.update(deadband(-gamepad1.left_stick_y), deadband(gamepad1.left_stick_x),
                deadband(gamepad1.right_stick_x), DRIVE_POWER);

        TARGET_TICKS_S = Double.isFinite(TARGET_TICKS_S) ? Range.clip(TARGET_TICKS_S
                + 20 * ((gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0)), 0, MAX_SPEED) : 1500;
        int boardStep = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        if (boardStep != 0) {
            boardPosition = Board.clipPosition(boardPosition + 0.005 * boardStep);
            board.setPosition(boardPosition);
        }
        if (gamepad1.xWasPressed()) enabled = !enabled;
        double measured = flywheel.getVelocity();
        if (!Double.isFinite(measured) || Math.abs(measured) > 2200) {
            stopAll(); show(); return;
        }
        flywheel.setVelocity(enabled ? TARGET_TICKS_S : 0);
        if (enabled) feed(1);
        else if (gamepad1.left_bumper) feed(-1);
        else if (gamepad1.left_trigger_pressed) feed(1);
        else feed(0);
        show();
    }

    private static double deadband(double value) { return Math.abs(value) < 0.05 ? 0 : value; }

    private void feed(double power) { intake.setPower(power); trans.setPower(power); }
    private void stopAll() {
        drive.stop();
        enabled = false;
        if (intake != null) intake.setPower(0);
        if (trans != null) trans.setPower(0);
        if (flywheel != null) flywheel.setVelocity(0);
    }

    private void show() {
        boolean ready = poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        telemetry.addData("Target / Current velocity (ticks/s)", "%.0f / %.1f",
                TARGET_TICKS_S, flywheel.getVelocity());
        telemetry.addData("Board position", "%.3f", boardPosition);
        telemetry.addData("Distance (in)", "%.2f", ready ? Math.hypot(
                Position.GOAL_1.getX() - Pinpoint.pp.getPosX(DistanceUnit.INCH),
                Position.GOAL_1.getY() - Pinpoint.pp.getPosY(DistanceUnit.INCH)) : Double.NaN);
        telemetry.addData("Angle (deg)", "%.1f", ready ? Pinpoint.pp.getHeading(AngleUnit.DEGREES) : Double.NaN);
        telemetry.update();
    }

    @Override public void stop() {
        stopAll();
    }
}
