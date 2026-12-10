package org.firstinspires.ftc.teamcode.Test.Manual;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
@TeleOp(name = "Manual Test", group = "Test")
public class ManualTest extends OpMode {
    private static final double BOARD_POSITION = 0.399;
    private static final double GATE_CLOSED_POSITION = 0.0;
    private static final double GATE_OPEN_POSITION = 0.3;
    public static double GATE_DELAY_S = 0.2;
    public static double FEED_DURATION_S = 0.35;

    private DcMotor leftFront, leftBack, rightFront, rightBack;
    private DcMotorEx intake, trans, flywheel;
    private ServoImplEx gate, board;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean shooting;

    @Override
    public void init() {
        leftFront = hardwareMap.get(DcMotor.class, "lf");
        leftBack = hardwareMap.get(DcMotor.class, "lb");
        rightFront = hardwareMap.get(DcMotor.class, "rf");
        rightBack = hardwareMap.get(DcMotor.class, "rb");

        // 与 ManualOpMode 的方向一致。
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor motor : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        intake = hardwareMap.get(DcMotorEx.class, "INTAKE");
        trans = hardwareMap.get(DcMotorEx.class, "TRANS");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        for (DcMotorEx motor : new DcMotorEx[]{intake, trans, flywheel}) {
            motor.setMotorEnable();
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        board = hardwareMap.get(ServoImplEx.class, "board");
        board.setPwmRange(new PwmControl.PwmRange(500, 2500));
        board.setDirection(Servo.Direction.FORWARD);
        board.setPosition(BOARD_POSITION);
        board.setPwmEnable();
        gate = hardwareMap.get(ServoImplEx.class, "gate");
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gate.setDirection(Servo.Direction.FORWARD);
        gate.setPosition(GATE_CLOSED_POSITION);
        gate.setPwmEnable();
        shooting = false;
        showTelemetry();
    }

    @Override
    public void start() {
        flywheel.setPower(1);
    }

    @Override
    public void loop() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        // 按住 X 使用 30% 底盘功率。
        double driveScale = gamepad1.x ? 0.3 : 1.0;

        leftFront.setPower((y + x + rx) / d * driveScale);
        rightFront.setPower((y - x - rx) / d * driveScale);
        leftBack.setPower((y - x + rx) / d * driveScale);
        rightBack.setPower((y + x - rx) / d * driveScale);

        // START 后单电机飞轮以 +1 功率常开。
        flywheel.setPower(1);

        if (gamepad1.rightTriggerWasPressed() && !shooting) {
            shooting = true;
            timer.reset();
            gate.setPosition(GATE_OPEN_POSITION);
        }

        // 用计时推进发射，底盘每轮仍然更新。
        if (shooting) {
            double elapsed = timer.seconds();
            if (elapsed >= GATE_DELAY_S + FEED_DURATION_S) {
                setFeedPower(0, 0);
                gate.setPosition(GATE_CLOSED_POSITION);
                shooting = false;
            } else if (elapsed >= GATE_DELAY_S) {
                setFeedPower(1, 1);
            } else {
                setFeedPower(0, 0);
            }
        } else {
            setFeedPower(gamepad1.left_trigger_pressed ? 1 : 0, 0);
        }

        telemetry.addData("Forward y", "%.2f", y);
        telemetry.addData("Strafe x", "%.2f", x);
        telemetry.addData("Rotate rx", "%.2f", rx);
        telemetry.addData("Drive scale", driveScale);
        telemetry.addData("lf / lb power", "%.2f / %.2f", leftFront.getPower(), leftBack.getPower());
        telemetry.addData("rf / rb power", "%.2f / %.2f", rightFront.getPower(), rightBack.getPower());
        showTelemetry();
    }

    private void setFeedPower(double intakePower, double transPower) {
        intake.setPower(intakePower);
        trans.setPower(transPower);
    }

    private void showTelemetry() {
        telemetry.addLine("有头底盘：左摇杆移动，右摇杆左右转向，松开停止");
        telemetry.addLine("START 后单电机 flywheel 常开 +1；按住 X 慢速；L2 吸取，R2 发射一次");
        telemetry.addData("State", shooting
                ? (timer.seconds() < GATE_DELAY_S ? "GATE DELAY" : "FEEDING") : "IDLE");
        telemetry.addData("Shot elapsed (s)", shooting ? timer.seconds() : 0);
        telemetry.addData("Gate delay / feed duration (s)", "%.2f / %.2f", GATE_DELAY_S, FEED_DURATION_S);
        telemetry.addData("Gate command", gate.getPosition());
        telemetry.addData("Board command", board.getPosition());
        telemetry.addData("INTAKE / TRANS power", "%.1f / %.1f", intake.getPower(), trans.getPower());
        telemetry.addData("Flywheel power", "%.1f", flywheel.getPower());
        telemetry.addData("Flywheel velocity (ticks/s)", flywheel.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        setFeedPower(0, 0);
        flywheel.setPower(0);
        gate.setPosition(GATE_CLOSED_POSITION);
        shooting = false;
    }
}
