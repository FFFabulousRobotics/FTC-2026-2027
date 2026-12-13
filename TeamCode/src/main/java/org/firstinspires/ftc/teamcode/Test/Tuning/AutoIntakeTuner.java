package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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

/** START1 手动示教。从按 X 的这一帧到 STOP，每轮记录手柄、位姿和机构动作。 */
@Configurable
@TeleOp(name = "Auto Intake Tuner", group = "Tuning")
public class AutoIntakeTuner extends OpMode {
    // Panel 调整总净前进量（英寸），每次按十字键上锁定一组。
    public static double totalAdvanceIn = 1.25;
    private static final double BACK_IN = 2.0;
    private static final double ROCK_POWER = 0.20;
    private static final int CYCLES = TimeConstants.INTAKE_ROCK_CYCLES;

    private final Intake intake = new Intake();
    private final FlowerTaker flower = new FlowerTaker();
    private final Gate gate = new Gate();
    private final ElapsedTime clock = new ElapsedTime();
    private Follower follower;
    private Pose anchor;
    private double rockStart, advance, offset;
    private int step, samples;
    private String action;
    private BufferedWriter writer;
    private String logStatus;
    private double recordingStart, lastFlush;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(Position.START_POSE_1);
        gate.init(hardwareMap);
        intake.init(hardwareMap);
        flower.init(hardwareMap);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("放在 START1，按 START 后按 X 开始录制，STOP 保存");
        telemetry.addLine("LT 吸取，LB 反吐，Y 取花，RB 慢速，↑ 震荡，B 停止动作");
        telemetry.update();
    }

    @Override
    public void start() {
        anchor = null;
        logStatus = "待录制，按 X 开始";
        action = "OFF";
        follower.startTeleopDrive(true);
        clock.reset();
    }

    private void beginRecording(double now) {
        recordingStart = lastFlush = now;
        samples = 0;
        File file = new File(AppUtil.FIRST_FOLDER, "auto_intake_" + System.currentTimeMillis() + ".csv");
        try {
            writer = new BufferedWriter(new FileWriter(file));
            writer.write("time_s,x_in,y_in,heading_deg,phase,target_offset_in,intake,flower_down,flower_pos,"
                    + "lx,ly,rx,ry,lt,rt,lb,rb,a,b,x,y,up,down,left,right,ls,rs,start,back,guide,event\n");
            logStatus = file.getName();
        } catch (IOException e) {
            logError(e);
        }
    }

    @Override
    public void loop() {
        double now = clock.seconds();
        boolean begin = gamepad1.xWasPressed() && writer == null;
        if (begin) beginRecording(now);
        boolean toggle = gamepad1.yWasPressed();
        boolean test = gamepad1.dpadUpWasPressed();
        boolean steering = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > 0.15
                || Math.abs(gamepad1.right_stick_x) > 0.15;
        boolean cancel = gamepad1.b || steering || gamepad1.left_bumper;
        String event = begin ? "START" : "";

        if (anchor != null && (cancel || now - rockStart >= TimeConstants.INTAKE_WAIT)) {
            event = cancel ? "CANCEL" : "END";
            anchor = null;
            follower.setTeleOpDrive(0, 0, 0, true);
            follower.startTeleopDrive(true);
        }
        if (gamepad1.b) {
            if (gamepad1.bWasPressed()) event = "STOP_INPUT";
            flower.closetheTaker();
        } else if (toggle) {
            flower.toggle();
        }
        if (test && !cancel && anchor == null && event.isEmpty()) {
            anchor = follower.getPose().copy();
            rockStart = now;
            step = -1;
            advance = Double.isFinite(totalAdvanceIn) ? Math.max(0, totalAdvanceIn) : 1.25;
        }

        if (anchor != null) {
            if (rock(now - rockStart)) event = step == 0 ? "BEGIN" : "TURN";
        } else {
            follower.setMaxPowerScaling(gamepad1.right_bumper ? 0.30 : 0.65);
            if (gamepad1.b) follower.setTeleOpDrive(0, 0, 0, true);
            else follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x, true);
        }
        if (!gamepad1.b && (anchor != null || gamepad1.left_trigger_pressed)) {
            intake.intake();
            action = "IN";
        } else if (!gamepad1.b && gamepad1.left_bumper) {
            intake.kick();
            action = "OUT";
        } else {
            intake.stop();
            action = "OFF";
        }
        flower.update();
        follower.update();
        record(now, event);

        Pose pose = follower.getPose();
        telemetry.addData("CSV", logStatus);
        telemetry.addData("X / Y / °", "%.2f / %.2f / %.1f", pose.getX(), pose.getY(),
                AngleUnit.normalizeDegrees(Math.toDegrees(pose.getHeading())));
        if (writer != null) telemetry.addData("录制中", "%.1f s / %d 帧", now - recordingStart, samples);
        telemetry.addData("吸取 / 取花", "%s / %s", action, flower.state());
        if (anchor == null) {
            telemetry.addLine("LT 吸取，LB 反吐，Y 取花，RB 慢速，STOP 保存");
            telemetry.addData("↑ 震荡", "净前进 %.2f in，B 停止动作", totalAdvanceIn);
        } else {
            telemetry.addData("震荡", "%d/%d %s，目标 %+.2f in，B 或摇杆取消",
                    step / 2 + 1, CYCLES, step % 2 == 0 ? "退" : "进", offset);
        }
        telemetry.update();
    }

    // 只在换向时下发短直线。每个目标相对震荡起点计算，避免停车偏差累积。
    private boolean rock(double elapsed) {
        double progress = elapsed / (TimeConstants.INTAKE_WAIT / CYCLES);
        int cycle = (int) progress;
        boolean back = progress < cycle + TimeConstants.INTAKE_BACK_FRACTION;
        int next = 2 * cycle + (back ? 0 : 1);
        if (next == step) return false;
        step = next;
        offset = back ? cycle * advance / CYCLES - BACK_IN : (cycle + 1) * advance / CYCLES;
        double h = anchor.getHeading();
        Pose target = new Pose(anchor.getX() + offset * Math.cos(h), anchor.getY() + offset * Math.sin(h), h);
        follower.followPath(follower.pathBuilder()
                .addPath(new BezierLine(follower.getPose(), target))
                .setConstantHeadingInterpolation(h).build(), ROCK_POWER, false);
        return true;
    }

    private void record(double now, String event) {
        if (writer == null) return;
        Pose p = follower.getPose();
        try {
            String phase = anchor == null ? "MANUAL" : (step % 2 == 0 ? "BACK" : "FORWARD");
            writer.write((now - recordingStart) + "," + p.getX() + "," + p.getY() + ","
                    + AngleUnit.normalizeDegrees(Math.toDegrees(p.getHeading())) + "," + phase + ","
                    + (anchor == null ? 0 : offset) + "," + action + "," + flower.state() + "," + flower.position()
                    + "," + gamepad1.left_stick_x + "," + gamepad1.left_stick_y
                    + "," + gamepad1.right_stick_x + "," + gamepad1.right_stick_y
                    + "," + gamepad1.left_trigger + "," + gamepad1.right_trigger
                    + "," + gamepad1.left_bumper + "," + gamepad1.right_bumper
                    + "," + gamepad1.a + "," + gamepad1.b + "," + gamepad1.x + "," + gamepad1.y
                    + "," + gamepad1.dpad_up + "," + gamepad1.dpad_down + "," + gamepad1.dpad_left
                    + "," + gamepad1.dpad_right + "," + gamepad1.left_stick_button + "," + gamepad1.right_stick_button
                    + "," + gamepad1.start + "," + gamepad1.back + "," + gamepad1.guide + "," + event + "\n");
            samples++;
            if (!event.isEmpty() || now - lastFlush >= 0.5) {
                writer.flush();
                lastFlush = now;
            }
        } catch (IOException e) {
            logError(e);
        }
    }

    private void logError(IOException e) {
        logStatus = "录制失败 " + e.getMessage();
        if (writer != null) {
            try { writer.close(); } catch (IOException ignored) { }
            writer = null;
        }
    }

    @Override
    public void stop() {
        follower.breakFollowing();
        intake.stop();
        flower.closetheTaker();
        gate.close();
        action = "OFF";
        record(clock.seconds(), "STOP");
        if (writer != null) {
            try { writer.close(); } catch (IOException e) { logError(e); }
            writer = null;
        }
    }
}
