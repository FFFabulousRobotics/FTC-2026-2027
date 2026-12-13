package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathBuilder;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "NewBeeAuto", group = "Auto")
public class NewBeeAuto extends OpMode {
    private enum State { WARMUP, SHOOT_PRE, SHOOT, KICK, TO_PRE, PRE, INTAKING, COLLECT, TO_SHOOT, PARK, DONE }

    protected Follower follower;
    private Pose lastPose;
    private final Shoot shoot = new Shoot();
    private final Turret turret = new Turret();
    private final Board board = new Board();
    private final Intake intake = new Intake();
    private final FlowerTaker flowerTaker = new FlowerTaker();
    private final Gate gate = new Gate();
    private final ElapsedTime timer = new ElapsedTime();

    private static final Pose TURN_1 = new Pose(58, 109);
    private static final Pose TURN_2 = new Pose(47.17, 109);
    private static final double TURN_POWER = 0.45;
    private static final double INTAKE_POWER = 0.30;
    private static final double ROCK_POWER = 0.20;
    private static final double ROCK_BACK_IN = 2.0;
    private static final double ROCK_TOTAL_ADVANCE_IN = 0.75;
    private int rockStep;
    private State state;
    private int shots;
    private Pose pre, taking;
    private boolean useFlowerTaker;
    private final boolean pathOnly;

    public NewBeeAuto() {
        this(false);
    }

    protected NewBeeAuto(boolean pathOnly) {
        this.pathOnly = pathOnly;
    }

    @Override
    public void init() {
        lastPose = null;
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Position.START_POSE_1);
        if (!pathOnly) {
            // 发射机构读取 Follower 本轮更新的同一个 Pinpoint。
            Pinpoint.pp = ((PinpointLocalizer) follower.getPoseTracker().getLocalizer()).getPinpoint();
            gate.init(hardwareMap);
            intake.init(hardwareMap);
            flowerTaker.init(hardwareMap);
            shoot.init(hardwareMap);
            shoot.setShootMode(false);
            board.init(hardwareMap);
            turret.init(hardwareMap);
        }
        shots = 0;
        telemetry.addLine(pathOnly ? "START1 · 仅跑双花路径" : "START1 · 预装球起步");
        telemetry.update();
    }

    @Override
    public void start() {
        // START1 与 SHOOT1 重合。
        enter(pathOnly ? State.SHOOT_PRE : State.WARMUP);
    }

    private void enter(State next) {
        state = next;
        timer.reset();
    }

    @Override
    public void loop() {
        follower.update();
        lastPose = follower.getPose();
        double dt = timer.seconds();
        if (!pathOnly && shots < totalShots()) {
            double velocity = shoot.update();
            board.update(state == State.SHOOT ? dt : 0.0);
            flowerTaker.update();
            turret.update();
            telemetry.addData("Target / Current", "%.0f / %.0f", shoot.getTargetVelocity(), velocity);
        }

        switch (state) {
            case WARMUP:
                // 上方仍逐轮更新飞轮、背板、云台和定位，预热时保持闸门关闭。
                telemetry.addData("预热剩余 (s)", "%.1f", Math.max(0, TimeConstants.FLYWHEEL_WARMUP - dt));
                if (dt >= TimeConstants.FLYWHEEL_WARMUP) enter(State.SHOOT_PRE);
                break;
            case SHOOT_PRE:
                if (dt >= TimeConstants.SHOOT_PRE_WAIT) {
                    if (!pathOnly) gate.open();
                    enter(State.SHOOT);
                }
                break;
            case SHOOT:
                if (dt >= TimeConstants.SHOOT_WAIT) {
                    shots++;
                    if (!pathOnly) {
                        gate.close();
                        intake.kick();
                        if (shots == totalShots()) shoot.stop();
                    }
                    enter(State.KICK);
                } else if (!pathOnly && dt >= TimeConstants.SHOOT_FEED_DELAY) {
                    intake.feed();
                }
                break;
            case KICK:
                if (dt >= TimeConstants.KICK_WAIT) {
                    if (!pathOnly) intake.stop();
                    if (shots == totalShots()) {
                        toPark();
                        enter(State.PARK);
                    } else {
                        toPickup(shots);
                        enter(State.TO_PRE);
                    }
                }
                break;
            case TO_PRE:
                if (!follower.isBusy()) {
                    if (!pathOnly) {
                        if (useFlowerTaker) flowerTaker.opentheTaker();
                        intake.intake();
                    }
                    enter(State.PRE);
                }
                break;
            case PRE:
                if (dt >= TimeConstants.INTAKE_PRE_WAIT) {
                    follower.followPath(follower.pathBuilder()
                            .addPath(new BezierLine(pre, taking))
                            .setConstantHeadingInterpolation(pre.getHeading())
                            .build(), INTAKE_POWER, false);
                    enter(State.INTAKING);
                }
                break;
            case INTAKING:
                if (!follower.isBusy()) {
                    rockStep = -1;
                    enter(State.COLLECT);
                    rockIntake(0);
                }
                break;
            case COLLECT:
                if (dt < TimeConstants.INTAKE_WAIT) {
                    rockIntake(dt);
                } else {
                    if (!pathOnly) {
                        if (useFlowerTaker) flowerTaker.closetheTaker();
                        intake.stop();
                    }
                    // 从晃动结束时的实测位姿退回预备点，接原返程曲线。
                    PathBuilder path = follower.pathBuilder()
                            .addPath(new BezierLine(lastPose, pre))
                            .setConstantHeadingInterpolation(pre.getHeading());
                    toShoot(shots, path);
                    enter(State.TO_SHOOT);
                }
                break;
            case TO_SHOOT:
                if (!follower.isBusy()) enter(State.SHOOT_PRE);
                break;
            case PARK:
                if (!follower.isBusy()) enter(State.DONE);
                break;
            case DONE:
                break;
        }

        reportPath();
        telemetry.update();
    }

    private void rockIntake(double seconds) {
        double progress = seconds / (TimeConstants.INTAKE_WAIT / TimeConstants.INTAKE_ROCK_CYCLES);
        int cycle = (int) progress;
        boolean back = progress < cycle + TimeConstants.INTAKE_BACK_FRACTION;
        int step = cycle * 2 + (back ? 0 : 1);
        if (step == rockStep) return;
        rockStep = step;

        // 以实测吸取点为基准，每轮退 2 in、进 2.15 in，避免用上一轮的停车误差累加目标。
        double advance = ROCK_TOTAL_ADVANCE_IN / TimeConstants.INTAKE_ROCK_CYCLES;
        double offset = back ? cycle * advance - ROCK_BACK_IN : (cycle + 1) * advance;
        double heading = pre.getHeading();
        Pose target = new Pose(taking.getX() + offset * Math.cos(heading),
                taking.getY() + offset * Math.sin(heading), heading);
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierLine(lastPose, target))
                .setConstantHeadingInterpolation(heading)
                .build(), ROCK_POWER, false);
    }

    protected void reportPath() {
        telemetry.addData("State", "%s   %d/%d", state, shots, totalShots());
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°",
                lastPose.getX(), lastPose.getY(), Math.toDegrees(lastPose.getHeading()));
    }

    protected int totalShots() {
        return 3;
    }

    protected final void setPickup(Pose pre, Pose taking, boolean useFlowerTaker) {
        this.pre = pre;
        this.taking = taking;
        this.useFlowerTaker = useFlowerTaker;
    }

    protected void toPickup(int shots) {
        if (shots == 1) {
            setPickup(Position.FLOWER_1_PRED, Position.FLOWER_1_INTAKING, true);
            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierLine(Position.SHOOT_1, pre))
                    .setLinearHeadingInterpolation(Position.SHOOT_1.getHeading(), pre.getHeading())
                    .build(), 0.7, true);
        } else {
            setPickup(Position.FLOWER_2_PRED, Position.FLOWER_2_INTAKING, true);
            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierCurve(Position.SHOOT_2, TURN_1, TURN_2, pre))
                    .setHeadingInterpolation(HeadingInterpolator.reversedLinear(
                            Position.SHOOT_2.getHeading(), pre.getHeading()))
                    .build(), TURN_POWER, true);
        }
    }

    protected void toShoot(int shots, PathBuilder path) {
        if (shots == 1) {
            path.addPath(new BezierCurve(pre, new Pose(33, 47.17), new Pose(14, 110), Position.HIVE_EXIT))
                    .setLinearHeadingInterpolation(pre.getHeading(), Position.HIVE_EXIT.getHeading())
                    .addParametricCallback(0, () -> follower.setMaxPower(0.75))
                    .addPath(new BezierCurve(Position.HIVE_EXIT, new Pose(52, 110), new Pose(60, 113), Position.SHOOT_2))
                    .setConstantHeadingInterpolation(Position.SHOOT_2.getHeading());
        } else {
            path.addPath(new BezierCurve(pre, TURN_2, TURN_1, Position.SHOOT_2))
                    .setLinearHeadingInterpolation(pre.getHeading(), Position.SHOOT_2.getHeading());
        }
        follower.followPath(path.build(), TURN_POWER, true);
    }

    protected void toPark() {
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierCurve(Position.SHOOT_2, new Pose(60, 110), new Pose(39, 106.13), Position.PARK))
                .setLinearHeadingInterpolation(Position.SHOOT_2.getHeading(), Position.PARK.getHeading())
                .build(), 0.7, false);
    }

    @Override
    public void stop() {
        follower.breakFollowing();
        Pinpoint.recordAutoPose(lastPose);
        if (pathOnly) return;
        shoot.stop();
        intake.stop();
        gate.close();
        board.restore();
        flowerTaker.closetheTaker();
    }
}
