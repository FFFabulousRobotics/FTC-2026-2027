package org.firstinspires.ftc.teamcode.Test;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Auto.TimeConstants;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/** 只复现 START1 到左花的取球动作。测试坐标来自 auto_intake_1797127365620.csv。 */
@Autonomous(name = "Auto Intake Test", group = "Test")
public class AutoIntakeTest extends OpMode {
    private enum State {
        TO_PRE, LOWER, APPROACH, KICK, COLLECT, BACK, SETTLE, FORWARD, PAUSE, PUSH, FINISH, EXIT, DONE
    }

    // 单位为英寸。保留手动后退、再进时的少量横移，补推用最深点而非回弹后的位置。
    private static final Pose PRE = new Pose(25.36, 43.48, Math.toRadians(181.34));
    private static final Pose CONTACT = new Pose(14.16, 45.52, Math.toRadians(179.37));
    private static final Pose BACK = new Pose(17.73, 46.10, Math.toRadians(178.99));
    private static final Pose FORWARD = new Pose(14.84, 45.00, Math.toRadians(179.07));
    private static final Pose PUSH = new Pose(13.63, 44.95, Math.toRadians(178.42));
    private static final Pose EXIT = new Pose(19.52, 47.26, Math.toRadians(177.52));
    private static final double ROCK_POWER = 0.20;

    private final Intake intake = new Intake();
    private final FlowerTaker flower = new FlowerTaker();
    private final Gate gate = new Gate();
    private final ElapsedTime clock = new ElapsedTime();
    private Follower follower;
    private PathChain toPre, approach;
    private State state;
    private double entered;
    private BufferedWriter log;
    private String logStatus;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        Pose start = Position.START_POSE_1;
        follower.setStartingPose(start);
        gate.init(hardwareMap);
        intake.init(hardwareMap);
        flower.init(hardwareMap);

        // 先离底墙，再连续左转。用曲线代替手动停车转向和反复横移对正。
        Pose clear = new Pose(start.getX(), 17, start.getHeading());
        Pose diagonal = new Pose(49, 28.35, Math.toRadians(153));
        toPre = follower.pathBuilder()
                .addPath(new BezierLine(start, clear))
                .setConstantHeadingInterpolation(start.getHeading())
                .addPath(new BezierCurve(clear, new Pose(start.getX(), 23.5), new Pose(55, 25.3), diagonal))
                .setLinearHeadingInterpolation(clear.getHeading(), diagonal.getHeading())
                .addPath(new BezierCurve(diagonal, new Pose(37, 34.45), new Pose(31, 37.4),
                        new Pose(29, 43.48), PRE))
                .setLinearHeadingInterpolation(diagonal.getHeading(), PRE.getHeading())
                .build();
        approach = follower.pathBuilder()
                .addPath(new BezierCurve(PRE, new Pose(19, 43.48), new Pose(16.5, 45.52), CONTACT))
                .setLinearHeadingInterpolation(PRE.getHeading(), CONTACT.getHeading())
                .build();
        telemetry.addLine("START1 → 左花实吸 → 补推 → 退出停车");
        telemetry.update();
    }

    @Override
    public void start() {
        File file = new File(AppUtil.FIRST_FOLDER, "left_flower_test_" + System.currentTimeMillis() + ".csv");
        try {
            log = new BufferedWriter(new FileWriter(file));
            log.write("time_s,x_in,y_in,heading_deg,state,flower_pos\n");
            logStatus = file.getName();
        } catch (IOException e) {
            closeLog();
            logStatus = "无法记录 " + e.getMessage();
        }
        clock.reset();
        follower.followPath(toPre, 0.55, true);
        enter(State.TO_PRE);
    }

    private void enter(State next) {
        state = next;
        entered = clock.seconds();
    }

    private void move(State next, Pose target, boolean hold) {
        Pose from = follower.getPose();
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierLine(from, target))
                .setLinearHeadingInterpolation(from.getHeading(), target.getHeading())
                .build(), ROCK_POWER, hold);
        enter(next);
    }

    @Override
    public void loop() {
        follower.update();
        flower.update();
        double dt = clock.seconds() - entered;
        switch (state) {
            case TO_PRE:
                if (!follower.isBusy()) {
                    flower.opentheTaker();
                    enter(State.LOWER);
                }
                break;
            case LOWER:
                if (dt >= 0.40) {
                    follower.followPath(approach, 0.30, true);
                    enter(State.APPROACH);
                }
                break;
            case APPROACH:
                if (!follower.isBusy()) {
                    intake.kick();
                    enter(State.KICK);
                }
                break;
            case KICK:
                if (dt >= TimeConstants.KICK_WAIT) {
                    intake.intake();
                    enter(State.COLLECT);
                }
                break;
            case COLLECT:
                if (dt >= 1.50) move(State.BACK, BACK, true);
                break;
            case BACK:
                if (!follower.isBusy()) enter(State.SETTLE);
                break;
            case SETTLE:
                if (dt >= 0.45) move(State.FORWARD, FORWARD, true);
                break;
            case FORWARD:
                if (!follower.isBusy()) enter(State.PAUSE);
                break;
            case PAUSE:
                // 到达最深点后松开底盘，允许像手动时一样回弹。
                if (dt >= 0.25) move(State.PUSH, PUSH, false);
                break;
            case PUSH:
                if (!follower.isBusy()) enter(State.FINISH);
                break;
            case FINISH:
                if (dt >= 0.50) {
                    intake.stop();
                    move(State.EXIT, EXIT, false);
                }
                break;
            case EXIT:
                if (!follower.isBusy()) {
                    flower.closetheTaker();
                    enter(State.DONE);
                }
                break;
            case DONE:
                break;
        }

        Pose p = follower.getPose();
        double heading = AngleUnit.normalizeDegrees(Math.toDegrees(p.getHeading()));
        double now = clock.seconds();
        if (log != null) {
            try {
                log.write(now + "," + p.getX() + "," + p.getY() + "," + heading + "," + state
                        + "," + flower.position() + "\n");
            } catch (IOException e) {
                closeLog();
                logStatus = "记录中断 " + e.getMessage();
            }
            if (state == State.DONE) closeLog();
        }
        telemetry.addData("State", "%s  %.2f s", state, now - entered);
        telemetry.addData("X / Y / Heading", "%.2f / %.2f / %.1f°", p.getX(), p.getY(), heading);
        telemetry.addData("CSV", logStatus);
        telemetry.update();
    }

    private void closeLog() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException e) {
            logStatus = "保存失败 " + e.getMessage();
        }
        log = null;
    }

    @Override
    public void stop() {
        follower.breakFollowing();
        intake.stop();
        flower.closetheTaker();
        gate.close();
        closeLog();
    }
}
