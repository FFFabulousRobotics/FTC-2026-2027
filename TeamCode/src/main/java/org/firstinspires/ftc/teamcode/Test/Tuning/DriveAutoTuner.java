package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;

@TeleOp(name = "Drive Auto Tuner", group = "Tuning")
public class DriveAutoTuner extends OpMode {
    private static final double FORWARD_POWER = 0.20, STRAFE_POWER = 0.26;
    private static final double DISTANCE_CM = 35, SETTLE_S = 0.4;
    private static final double TURN_WEIGHT_CM = 30;
    private static final String[] DIRECTIONS = {"前", "后", "左", "右"};
    private static final int[] SIGN = {1, -1, -1, 1}; // Drive 正方向为前、右
    private enum State { IDLE, MOVE, SETTLE, DONE, STOPPED }

    private final Drive drive = new Drive();
    private final Pinpoint pinpoint = new Pinpoint();
    private final ElapsedTime timer = new ElapsedTime();
    private State state = State.IDLE;
    private Trial current, baseline, best;
    private int round, leg, bestRound;
    private String scores;
    private double x, y, heading, originX, originY, startX, startY, startHeading;
    private double along, cross, turn, lastProgress, lastTime, moveTime;
    private String status = "空出四周各 1 米，保持静止，等待 Pinpoint 就绪";

    @Override public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        Pinpoint.pp.recalibrateIMU();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    @Override public void init_loop() {
        if (readPose()) status = "START 后按 X 开始，B 停止";
        show();
    }

    private boolean readPose() {
        pinpoint.update();
        x = Pinpoint.pp.getPosX(DistanceUnit.CM);
        y = Pinpoint.pp.getPosY(DistanceUnit.CM);
        heading = Pinpoint.pp.getHeading(AngleUnit.RADIANS);
        return Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
    }

    @Override public void loop() {
        boolean start = gamepad1.xWasPressed();
        if (gamepad1.b) {
            abort("B 已停止");
        } else if (state == State.MOVE || state == State.SETTLE) {
            if (!readPose()) abort("Pinpoint 异常");
            else updateLeg();
        } else if ((start || state == State.IDLE) && !readPose()) {
            status = "等待 Pinpoint 就绪，静止后按 X";
        } else if (start) {
            originX = x;
            originY = y;
            round = 1;
            scores = "";
            baseline = best = null;
            beginTrial(new Trial(1, 1, 1, 1));
        } else if (state == State.IDLE) {
            status = "X 开始，B 停止";
        }
        show();
    }

    private void beginTrial(Trial trial) {
        current = trial;
        drive.setFactors(trial.lf, trial.rf, trial.lb, trial.rb);
        leg = 0;
        beginLeg();
    }

    private void beginLeg() {
        startX = x;
        startY = y;
        startHeading = heading;
        along = cross = turn = lastProgress = lastTime = moveTime = 0;
        timer.reset();
        state = State.MOVE;
        status = round == 1 ? "基准测试" : "修正复测";
        if (leg < 2) drive.update(SIGN[leg], 0, 0, FORWARD_POWER);
        else drive.update(0, SIGN[leg], 0, STRAFE_POWER);
    }

    private void updateLeg() {
        double dx = x - startX, dy = y - startY;
        double forward = dx * Math.cos(startHeading) + dy * Math.sin(startHeading);
        double right = dx * Math.sin(startHeading) - dy * Math.cos(startHeading);
        along = SIGN[leg] * (leg < 2 ? forward : right);
        cross = leg < 2 ? right : forward;
        turn = AngleUnit.normalizeRadians(startHeading - heading); // 顺时针为正
        double t = timer.seconds();
        if (state == State.MOVE) moveTime = t;

        if (Math.hypot(x - originX, y - originY) > 55 || along < -2 || along > 45
                || Math.abs(cross) > 9 || Math.abs(turn) > Math.toRadians(15)) {
            abort("偏移过大，请检查方向、定位和场地");
            return;
        }
        if (state == State.MOVE) {
            if (along >= DISTANCE_CM) {
                drive.stop();
                state = State.SETTLE;
                timer.reset();
            } else if (t >= 4) {
                abort("4 秒内未走完 35 cm");
            } else if (along >= lastProgress + 1) {
                lastProgress = along;
                lastTime = t;
            } else if (t - lastTime >= 0.7) {
                abort("连续 0.7 秒进度不足 1 cm");
            }
        } else if (t >= SETTLE_S) {
            if (along < DISTANCE_CM - 3) {
                abort("停车回退过大");
                return;
            }
            current.record(leg, along, cross, turn);
            if (++leg < 4) beginLeg();
            else finishTrial();
        }
    }

    private void finishTrial() {
        scores += String.format("%.2f  ", current.score());
        if (baseline == null) baseline = current;
        if (best == null || current.score() < best.score()) {
            best = current;
            bestRound = round;
        }
        if (round == 3 || (round > 1 && best.score() < 0.5)) {
            drive.setFactors(best.lf, best.rf, best.lb, best.rb);
            state = State.DONE;
            status = best == baseline ? "未改善，保留全 1" : "复测完成，仅本次有效";
            return;
        }
        round++;
        beginTrial(best.corrected(best == current ? 0.65 : 0.325));
    }

    private void abort(String reason) {
        drive.stop();
        state = State.STOPPED;
        status = reason + "，X 从全 1 重测";
    }

    @Override public void stop() {
        drive.stop();
    }

    private void show() {
        telemetry.addLine(status);
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        if (state == State.MOVE || state == State.SETTLE
                || (state == State.STOPPED && round > 0 && leg < DIRECTIONS.length)) {
            telemetry.addData("轮次 / 方向", "%d/3  %s  %s", round, DIRECTIONS[leg], state);
            telemetry.addData("功率 / 移动用时", "%.2f / %.2f s", leg < 2 ? FORWARD_POWER : STRAFE_POWER, moveTime);
            telemetry.addData("行程 / 偏移 / 转角", "%.1f cm / %+.1f cm / %+.1f°",
                    along, cross, Math.toDegrees(turn));
        }
        if (best != null) {
            telemetry.addData("各轮综合误差 (cm)", "%s 最优第 %d 轮", scores, bestRound);
            telemetry.addData("基准估计偏差 LF/RF/LB/RB", "%+.1f%% / %+.1f%% / %+.1f%% / %+.1f%%",
                    100 * baseline.lfError(), 100 * baseline.rfError(),
                    100 * baseline.lbError(), 100 * baseline.rbError());
            telemetry.addData("最优 LF / RF / LB / RB", "%.4f / %.4f / %.4f / %.4f",
                    best.lf, best.rf, best.lb, best.rb);
            telemetry.addData("最优 偏移 RMS / 转角 RMS", "%.2f cm / %.2f°",
                    Math.sqrt(best.crossSq / 4), Math.toDegrees(Math.sqrt(best.turnSq / 4)));
        }
        telemetry.update();
    }

    // Pinpoint 只能估计四轮的相对差异。反向行程统一符号后，分离对角、左右和前后差。
    static class Trial {
        final double lf, rf, lb, rb;
        double diagonal, side, axle, crossSq, turnSq;

        Trial(double lf, double rf, double lb, double rb) {
            this.lf = lf;
            this.rf = rf;
            this.lb = lb;
            this.rb = rb;
        }

        void record(int leg, double along, double cross, double turn) {
            crossSq += cross * cross;
            turnSq += turn * turn;
            // 用中间航向消除转动引起的弧线偏移，再估计麦轮串轴误差。
            double half = (leg < 2 ? turn : -turn) / 2;
            double drift = SIGN[leg] * cross * Math.cos(half) - along * Math.sin(half);
            diagonal += drift / along / 4;
            double yaw = SIGN[leg] * turn * TURN_WEIGHT_CM / along;
            if (leg < 2) side += yaw / 2;
            else axle += yaw / 2;
        }

        double score() {
            return Math.sqrt((crossSq + TURN_WEIGHT_CM * TURN_WEIGHT_CM * turnSq) / 4);
        }

        double lfError() { return diagonal + side + axle; }
        double rfError() { return -diagonal - side + axle; }
        double lbError() { return -diagonal + side - axle; }
        double rbError() { return diagonal - side - axle; }

        Trial corrected(double gain) {
            return new Trial(trim(lf, gain * lfError()), trim(rf, gain * rfError()),
                    trim(lb, gain * lbError()), trim(rb, gain * rbError()));
        }

        private static double trim(double factor, double error) {
            return Range.clip(factor - error, 0.88, 1.12);
        }
    }
}
