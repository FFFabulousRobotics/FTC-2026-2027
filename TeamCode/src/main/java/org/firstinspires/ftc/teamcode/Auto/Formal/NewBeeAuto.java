package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "NewBeeAuto", group = "Auto")
public class NewBeeAuto extends OpMode {
    public enum PathState { START, WAIT_FIRST_SHOT, SHOOT_X, SHOOT, PARK, END }
    public static double FIRST_SHOT_WAIT_TIME = 3.0;
    public static double SHOT_VELOCITY = 1500.0;
    public static double PARK_TIMEOUT_S = 10.0;
    private static final double GATE_CLOSED = 0.0, GATE_OPEN = 0.3;
    private final Intake intake = new Intake();
    private final Pinpoint localization = new Pinpoint();
    private final Turret turret = new Turret();
    private final Board board = new Board();
    private final ElapsedTime timer = new ElapsedTime();
    private Follower follower;
    private DcMotorEx flywheel;
    private ServoImplEx gate;
    private PathState state = PathState.START;
    private Pose startPose, goal;
    private boolean poseApplied, intakeInitialized;

    @Override public void init() {
        gate = hardwareMap.get(ServoImplEx.class, "gate");
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gate.setDirection(Servo.Direction.FORWARD);
        gate.setPosition(GATE_CLOSED);
        gate.setPwmEnable();
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.init(hardwareMap);
        intakeInitialized = true;
        localization.init(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        startPose = Position.START_POSE_1;
        goal = Position.SHOOT_POSE_1;
        Pinpoint.pp.resetPosAndIMU();
        poseApplied = false;
        turret.init(hardwareMap, true);
        board.init(hardwareMap);
    }

    private void updateLocalization() {
        localization.update();
        if (!poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            follower.setStartingPose(startPose);
            localization.update();
            poseApplied = true;
        }
    }

    private boolean isReady() {
        return poseApplied && Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private void updateAiming() {
        if (isReady()) turret.update(
                Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH),
                Pinpoint.pp.getHeading(AngleUnit.DEGREES),
                Pinpoint.pp.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES),
                goal.getX(), goal.getY(), 0);
    }

    @Override public void init_loop() {
        updateLocalization();
        updateAiming();
        telemetry.addLine("固定 START_POSE_1；等待 3s → 固定 1500 发射 → PARK；背板不初始化");
        telemetry.addData("Pinpoint ready", isReady());
        telemetry.update();
    }

    @Override public void start() { state = PathState.START; }

    @Override public void loop() {
        if (state == PathState.PARK) follower.update();
        else updateLocalization();
        if (!isReady()) {
            if (state != PathState.START && state != PathState.END) {
                stop();
                telemetry.addLine("PP 未就绪，自动已停止，请重新 INIT");
            } else telemetry.addLine("等待 Pinpoint READY");
            telemetry.update();
            return;
        }
        board.update();
        switch (state) {
            case START:
                intake.stop();
                gate.setPosition(GATE_CLOSED);
                timer.reset();
                state = PathState.WAIT_FIRST_SHOT;
                break;
            case WAIT_FIRST_SHOT:
                if (timer.seconds() >= FIRST_SHOT_WAIT_TIME) state = PathState.SHOOT_X;
                break;
            case SHOOT_X:
                intake.stop();
                gate.setPosition(GATE_OPEN);
                timer.reset();
                state = PathState.SHOOT;
                break;
            case SHOOT:
                double distance = Math.hypot(goal.getX() - Pinpoint.pp.getPosX(DistanceUnit.INCH),
                        goal.getY() - Pinpoint.pp.getPosY(DistanceUnit.INCH));
                if (timer.seconds() >= (distance > 115 ? 0.6 : 0.55)) {
                    intake.stop();
                    gate.setPosition(GATE_CLOSED);
                    flywheel.setVelocity(0);
                    flywheel.setPower(0);
                    // 发射期间 PP 持续刷新；先同步 follower，再从当前位姿建立 PARK 路径。
                    follower.update();
                    Pose current = follower.getPose();
                    Path path = new Path(new BezierLine(current, Position.PARK));
                    path.setLinearHeadingInterpolation(current.getHeading(), Position.PARK.getHeading());
                    follower.followPath(path, false);
                    timer.reset();
                    state = PathState.PARK;
                } else if (timer.seconds() >= 0.2) intake.feed();
                break;
            case PARK:
                if (!follower.isBusy() || timer.seconds() >= PARK_TIMEOUT_S) stop();
                break;
            case END:
                break;
        }
        if (state == PathState.WAIT_FIRST_SHOT || state == PathState.SHOOT_X || state == PathState.SHOOT) {
            flywheel.setVelocity(Math.max(0, Math.min(1900, SHOT_VELOCITY)));
        }
        updateAiming();
        telemetry.addData("State", state);
        telemetry.addData("Flywheel measured (ticks/s)", flywheel.getVelocity());
        telemetry.update();
    }

    @Override public void stop() {
        state = PathState.END;
        if (follower != null) follower.breakFollowing();
        if (intakeInitialized) intake.stop();
        if (flywheel != null) {
            flywheel.setVelocity(0);
            flywheel.setPower(0);
        }
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }
}
