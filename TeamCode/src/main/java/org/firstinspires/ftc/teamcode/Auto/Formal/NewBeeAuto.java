package org.firstinspires.ftc.teamcode.Auto.Formal;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Auto.GoToPosition;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;

@Autonomous(name = "NewBeeAuto", group = "Auto")
public class NewBeeAuto extends OpMode {
    private enum State {
        WAIT_PP, AIM, SHOOT, TO_PRE, PRE, INTAKING, COLLECT, RETREAT, TO_SHOOT, PARK, DONE, FAILED
    }

    protected final GoToPosition go = new GoToPosition();
    private final Shoot shoot = new Shoot();
    private final Turret turret = new Turret();
    private final Board board = new Board();
    private final Intake intake = new Intake();
    private final FlowerTaker flowerTaker = new FlowerTaker();
    private final Gate gate = new Gate();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime stable = new ElapsedTime();

    private static final Pose HIVE_EXIT = new Pose(32, 110, Math.toRadians(-90));
    private static final Pose TURN_1 = new Pose(58, 109);
    private static final Pose TURN_2 = new Pose(47.17, 109);
    private static final double TURN_POWER = 0.45;
    private static final double INTAKE_POWER = 0.30;
    private State state;
    private int shots;
    private Pose pre, taking;
    private boolean useFlowerTaker;
    private double velocity;
    private String error;
    private final boolean pathOnly;

    public NewBeeAuto() {
        this(false);
    }

    protected NewBeeAuto(boolean pathOnly) {
        this.pathOnly = pathOnly;
    }

    @Override
    public void init() {
        go.init(hardwareMap);
        if (!pathOnly) {
            gate.init(hardwareMap);
            intake.init(hardwareMap);
            flowerTaker.init(hardwareMap);
            shoot.init(hardwareMap);
            shoot.setShootMode(false);
            board.init(hardwareMap);
            turret.init(hardwareMap);
        }
        shots = 0;
        error = null;
        enter(State.WAIT_PP);
    }

    @Override
    public void init_loop() {
        boolean ready = go.prepare(Position.START_POSE_1);
        Pose start = Position.START_POSE_1;
        telemetry.addData("START1", "%.2f / %.2f / %.1f°",
                start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
        telemetry.addData("Pinpoint", ready ? "就绪" : "校准中，保持静止");
        if (pathOnly) telemetry.addLine("仅跑双花路径，所有机构不启用");
        telemetry.update();
    }

    @Override
    public void start() {
        enter(State.WAIT_PP);
    }

    private void enter(State next) {
        state = next;
        timer.reset();
        if (next == State.AIM) stable.reset();
    }

    @Override
    public void loop() {
        if (state == State.WAIT_PP) {
            // START1 与 SHOOT1 重合，测试时直接计时停留。
            if (go.prepare(Position.START_POSE_1)) enter(pathOnly ? State.SHOOT : State.AIM);
            else if (timer.seconds() >= TimeConstants.READY_TIMEOUT) fail("起点定位超时");
        } else if (state != State.DONE && state != State.FAILED) {
            if (!go.update()) fail("定位异常");
            else if (state == State.PARK) {
                if (go.arrived()) {
                    go.stop();
                    enter(State.DONE);
                } else if (timer.seconds() >= TimeConstants.MOVE_TIMEOUT) fail("停车超时");
            } else updateAuto();
        }

        Pose pose = go.getPose();
        telemetry.addData("State", "%s   %d/%d", state, shots, totalShots());
        if (error != null) telemetry.addData("Error", error);
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        if (!pathOnly && state != State.PARK && state != State.DONE && state != State.FAILED) {
            telemetry.addData("Target / Current", "%.0f / %.0f", shoot.getTargetVelocity(), velocity);
        }
        telemetry.update();
    }

    private void updateAuto() {
        Turret.AimResult aim = null;
        if (!pathOnly) {
            velocity = shoot.update();
            board.update();
            flowerTaker.update();
            aim = turret.update();
        }
        double dt = timer.seconds();
        switch (state) {
            case AIM:
                boolean atShoot = shots == 0 ? go.near(Position.SHOOT_1) : go.arrived();
                boolean ready = atShoot && aim != null && aim.hasTarget && Math.abs(aim.aimErrorDeg) <= 3
                        && shoot.getTargetVelocity() > 0 && velocity > 0
                        && Math.abs(velocity - shoot.getTargetVelocity()) <= 40;
                if (!ready) {
                    stable.reset();
                } else if (stable.seconds() >= TimeConstants.SHOOT_STABLE) {
                    intake.stop();
                    gate.open();
                    enter(State.SHOOT);
                    break;
                }
                if (dt >= TimeConstants.READY_TIMEOUT) fail("发射未就绪");
                break;

            case SHOOT:
                if (dt >= TimeConstants.SHOOT_WAIT) {
                    if (!pathOnly) {
                        gate.close();
                        intake.stop();
                    }
                    shots++;
                    if (shots == totalShots()) {
                        if (!pathOnly) shoot.stop();
                        toPark();
                        enter(State.PARK);
                    } else {
                        toPickup(shots);
                        enter(State.TO_PRE);
                    }
                } else if (!pathOnly && dt >= TimeConstants.SHOOT_FEED_DELAY) {
                    intake.feed();
                }
                break;

            case TO_PRE:
                if (go.arrived()) {
                    if (!pathOnly) {
                        if (useFlowerTaker) flowerTaker.opentheTaker();
                        intake.intake();
                    }
                    enter(State.PRE);
                }
                break;

            case PRE:
                if (dt >= TimeConstants.INTAKE_PRE_WAIT) {
                    go.from(pre).lineTo(taking).follow(INTAKE_POWER);
                    enter(State.INTAKING);
                }
                break;

            case INTAKING:
                // 到吸取点后撤掉底盘动力，避免持续前推。
                if (go.near(taking, 0.5)) {
                    go.stop();
                    enter(State.COLLECT);
                }
                break;

            case COLLECT:
                if (dt >= TimeConstants.INTAKE_WAIT) {
                    if (!pathOnly) {
                        if (useFlowerTaker) flowerTaker.closetheTaker();
                        intake.stop();
                    }
                    go.from(taking).lineTo(pre).follow(0.45);
                    enter(State.RETREAT);
                }
                break;

            case RETREAT:
                if (go.arrived()) {
                    toShoot(shots);
                    enter(State.TO_SHOOT);
                }
                break;

            case TO_SHOOT:
                if (go.arrived()) enter(pathOnly ? State.SHOOT : State.AIM);
                break;
        }
        if (timer.seconds() >= TimeConstants.MOVE_TIMEOUT) fail("路径超时");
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
            go.from(Position.SHOOT_1).lineTo(pre).follow(0.7);
        } else {
            setPickup(Position.FLOWER_2_PRED, Position.FLOWER_2_INTAKING, true);
            go.from(Position.SHOOT_2).curveTo(TURN_1, TURN_2, pre).follow(TURN_POWER);
        }
    }

    protected void toShoot(int shots) {
        if (shots == 1) {
            go.from(pre).curveTo(new Pose(33, 47.17), new Pose(14, 110), HIVE_EXIT)
                    .curveTo(new Pose(52, 110), new Pose(60, 113), Position.SHOOT_2)
                    .follow(0.75);
        } else {
            go.from(pre).curveTo(TURN_2, TURN_1, Position.SHOOT_2).follow(TURN_POWER);
        }
    }

    protected void toPark() {
        go.from(Position.SHOOT_2).curveTo(new Pose(60, 110), new Pose(39, 106.13), Position.PARK)
                .follow(0.7);
    }

    private void fail(String reason) {
        error = state + " " + reason;
        stop();
        enter(State.FAILED);
    }

    @Override
    public void stop() {
        go.stop();
        if (pathOnly) return;
        shoot.stop();
        intake.stop();
        gate.close();
        flowerTaker.closetheTaker();
    }
}
