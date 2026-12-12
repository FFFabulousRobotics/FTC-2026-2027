package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Shoot;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.*;

/** 与 Shoot 共用功率公式，空载搜索 P/F。 */
@TeleOp(name = "Flywheel PF Auto Tuner", group = "Tuning")
public class FlywheelPFAutoTuner extends OpMode {
    static final double SEED_P = 0.0184, SEED_F = 0.00040;
    static final double LEAD_SECONDS = 1.5, PHASE_SECONDS = 1.8;
    static final double TOLERANCE = 40, HOLD_SECONDS = 0.3, TAIL_SECONDS = 0.5;
    private static final double[] TARGETS = {1500, 1800, 1200};
    private enum State { IDLE, SEARCH, VALIDATE, DONE, CANDIDATE, FAILED, STOPPED }
    private final ElapsedTime clock = new ElapsedTime();
    private DcMotorEx flywheel;
    private VoltageSensor battery;
    private State state = State.IDLE;
    private final Deque<Candidate> queue = new ArrayDeque<>();
    private Candidate current;
    private Trial baseline, best, second, latest;
    private Finalist finalist, winner;
    private Stats stats;
    private Trial activeTrial;
    private int stage, phase = -1, completed, validations;
    private double phaseStart, lastSample, runStart, measured, initialVoltage, sampledVoltage, lastVoltageTime;
    private File auditFile;
    private PrintWriter audit;
    private String status = "空载测试：X 开始；B 立即停止；约 2 分钟";

    @Override public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMotorEnable();
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (sensors.hasNext()) battery = sensors.next();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    @Override public void loop() {
        if (gamepad1.b) { finish(State.STOPPED, "B 已停止"); show(); return; }
        if (gamepad1.xWasPressed() && state != State.SEARCH && state != State.VALIDATE) begin();
        if (state != State.SEARCH && state != State.VALIDATE) { show(); return; }
        double now = clock.seconds();
        double dt = now - lastSample;
        if (dt > 0.25) { finish(State.FAILED, "采样间隔超过 250ms，结果无效；请排除卡顿后重测"); show(); return; }
        measured = Math.abs(flywheel.getVelocity());
        if (!Double.isFinite(measured) || measured > 2200) {
            finish(State.FAILED, "测速异常或超过 2200 ticks/s，已停止"); show(); return;
        }
        double elapsed = now - phaseStart;
        double target = phase < 0 ? 1000 : TARGETS[phase];
        if (phase < 0 && elapsed > 0.8 && measured < 50) {
            finish(State.FAILED, "未读到有效转速，检查 flywheel 编码器/电机配置"); show(); return;
        }
        flywheel.setPower(Shoot.flywheelPower(target, measured, current.p, current.f));
        if (dt < 0.01) { show(); return; }
        lastSample = now;
        if (now - lastVoltageTime >= 0.5) {
            sampledVoltage = voltage(); lastVoltageTime = now;
        }
        stats.add(elapsed, dt, target - measured);
        if (elapsed >= (phase < 0 ? LEAD_SECONDS : PHASE_SECONDS)) {
            if (phase < 0) {
                activeTrial.leadError = stats.rms();
                activeTrial.leadQualified = stats.rms() <= 80 && Math.abs(target - measured) <= 80;
                activeTrial.qualified = activeTrial.leadQualified;
                // 只比较同为 1000 ticks/s 稳速时的电压，避免把启动瞬间压降当成电池漂移。
                sampledVoltage = voltage();
                if (activeTrial.qualified && Double.isFinite(sampledVoltage)) {
                    if (!Double.isFinite(initialVoltage)) initialVoltage = sampledVoltage;
                    else if (Math.abs(sampledVoltage - initialVoltage) > 0.8) {
                        finish(State.FAILED, "同速条件下电压变化超过 0.8V，请换稳定电池重测"); show(); return;
                    }
                }
            } else activeTrial.include(stats.result());
            phase++;
            if (phase >= TARGETS.length) completeTrial();
            else beginPhase(clock.seconds());
        }
        show();
    }

    private void begin() {
        closeAudit();
        queue.clear();
        baseline = best = second = latest = null;
        finalist = winner = null;
        stage = completed = validations = 0;
        initialVoltage = Double.NaN;
        sampledVoltage = voltage();
        state = State.SEARCH;
        runStart = clock.seconds();
        try {
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            auditFile = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_trials_" + stamp + ".csv");
            audit = new PrintWriter(new OutputStreamWriter(new FileOutputStream(auditFile), StandardCharsets.UTF_8));
            audit.println("trial,label,p,f,qualified,score,mean_settled_only_s,worst_tail_rms,worst_directional_overshoot,lead_rms,voltage,settled_count,rms_1500,rms_1800,rms_1200");
        } catch (IOException e) { finish(State.FAILED, "无法保存实验记录：" + e.getMessage()); return; }
        queue.add(new Candidate(SEED_P, SEED_F, "实测 PF 基线"));
        startNext();
    }

    private void startNext() {
        current = queue.removeFirst();
        activeTrial = new Trial(current);
        phase = -1;
        beginPhase(clock.seconds());
        status = state == State.VALIDATE ? "前两组复测 " + (validations + 1) + "/4" : current.label;
    }

    private void beginPhase(double now) {
        phaseStart = lastSample = now;
        double duration = phase < 0 ? LEAD_SECONDS : PHASE_SECONDS;
        // 最后一段是降速阶跃，统计反向超调（低于目标），不把正常减速当成超调。
        stats = new Stats(duration, phase < 2);
    }

    private void completeTrial() {
        latest = activeTrial;
        latest.complete();
        completed++;
        audit.printf(Locale.US, "%d,%s,%.9f,%.9f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%d,%.3f,%.3f,%.3f%n",
                completed, current.label, current.p, current.f, latest.qualified, latest.score,
                latest.meanSettling(), latest.worstRms, latest.worstOvershoot, latest.leadError, sampledVoltage,
                latest.settled, latest.rms[0], latest.rms[1], latest.rms[2]);
        audit.flush();
        if (audit.checkError()) { finish(State.FAILED, "实验记录写入失败，已停止"); return; }
        if (state == State.VALIDATE) {
            validations++;
            finalist.addRetest(latest);
            if (validations == 2) {
                winner = finalist;
                queueRetests(second);
            } else if (validations == 4) {
                if (finalist.betterThan(winner)) winner = finalist;
                flywheel.setPower(0);
                saveWinner();
                return;
            }
        } else {
            if (baseline == null) baseline = latest;
            if (latest.betterThan(best)) {
                second = best;
                best = latest;
            } else if (latest.betterThan(second)) {
                second = latest;
            }
            if (queue.isEmpty()) nextStage();
        }
        startNext();
    }

    private void nextStage() {
        Candidate pivot = best.candidate;
        switch (stage++) {
            case 0:
                for (double f : new double[]{0.00020, 0.00023, 0.00030, 0.00035, 0.00050})
                    queue.add(new Candidate(SEED_P, f, "F 粗搜"));
                break;
            case 1:
                for (double p : new double[]{0.012, 0.015, 0.021, 0.024})
                    queue.add(new Candidate(p, pivot.f, "P 粗搜"));
                break;
            case 2:
                queue.add(new Candidate(pivot.p * 0.9, pivot.f, "P 精搜-"));
                queue.add(new Candidate(pivot.p * 1.1, pivot.f, "P 精搜+"));
                queue.add(new Candidate(pivot.p, pivot.f * 0.94, "F 精搜-"));
                queue.add(new Candidate(pivot.p, pivot.f * 1.06, "F 精搜+"));
                break;
            default:
                state = State.VALIDATE;
                queueRetests(best);
        }
    }

    private void queueRetests(Trial trial) {
        finalist = new Finalist(trial);
        Candidate c = trial.candidate;
        queue.add(new Candidate(c.p, c.f, "复测1"));
        queue.add(new Candidate(c.p, c.f, "复测2"));
    }

    private void saveWinner() {
        boolean passed = winner.passed();
        String name = passed ? "flywheel_pf_autotune" : "flywheel_pf_candidate";
        Candidate c = winner.candidate;
        Properties result = new Properties();
        result.setProperty("mode", "POWER_PF");
        result.setProperty("passed", Boolean.toString(passed));
        result.setProperty("p", Double.toString(c.p));
        result.setProperty("f", Double.toString(c.f));
        result.setProperty("retests_passed", Integer.toString(winner.passes));
        result.setProperty("mean_score", Double.toString(winner.meanScore()));
        result.setProperty("validation_rms", Double.toString(winner.worstRms));
        result.setProperty("settled_phases", Integer.toString(winner.settled));
        result.setProperty("mean_settled_only_s", Double.toString(winner.meanSettling()));
        result.setProperty("baseline_score", Double.toString(baseline.score));
        result.setProperty("baseline_passed", Boolean.toString(baseline.qualified));
        result.setProperty("tested_targets_ticks_s", "1500,1800,1200");
        result.setProperty("date", new Date().toString());
        File file = new File(AppUtil.FIRST_FOLDER, name + ".properties");
        File temporary = new File(AppUtil.FIRST_FOLDER, name + ".properties.tmp");
        try {
            try (Writer out = new OutputStreamWriter(new FileOutputStream(temporary), StandardCharsets.UTF_8)) {
                result.store(out, "Shoot power PF, no load, see passed for validation status");
            }
            if (!temporary.renameTo(file)) throw new IOException("无法替换结果文件");
            try (PrintWriter out = new PrintWriter(new OutputStreamWriter(
                    new FileOutputStream(new File(AppUtil.FIRST_FOLDER, name + ".txt")), StandardCharsets.UTF_8))) {
                out.println(passed ? "两轮复测通过" : "仅供参考，未通过两轮复测，不覆盖已验收参数");
                out.printf(Locale.US, "public static double P = %.10f;%npublic static double F = %.10f;%n", c.p, c.f);
                out.printf(Locale.US, "复测通过 %d/2，最差尾窗 RMS %.2f ticks/s，达稳 %d/6，达稳档平均耗时 %s%n",
                        winner.passes, winner.worstRms, winner.settled, timeText(winner.meanSettling()));
                out.printf(Locale.US, "三次平均评分 %.3f，基线首测 %.3f，越低越好%n", winner.meanScore(), baseline.score);
                if (out.checkError()) throw new IOException("结果文本写入失败");
            }
            finish(passed ? State.DONE : State.CANDIDATE,
                    (passed ? "复测通过，" : "未通过验收，仅供参考，") + "见 FIRST/" + name + ".txt");
        } catch (IOException e) { finish(State.FAILED, "结果保存失败：" + e.getMessage()); }
    }

    private static String timeText(double seconds) {
        return Double.isFinite(seconds) ? String.format(Locale.US, "%.3f s", seconds) : "未达稳";
    }

    private double voltage() {
        double v = battery == null ? Double.NaN : battery.getVoltage();
        return Double.isFinite(v) && v > 0 ? v : Double.NaN;
    }
    private void finish(State end, String message) {
        state = end; status = message; queue.clear();
        if (flywheel != null) flywheel.setPower(0);
        closeAudit();
    }
    private void closeAudit() { if (audit != null) { audit.close(); audit = null; } }
    @Override public void stop() { finish(State.STOPPED, "已停止，已保存结果仍保留"); }

    private void show() {
        telemetry.addData("State / trials", "%s / %d/18", state, completed);
        telemetry.addLine(status);
        if (state == State.DONE || state == State.CANDIDATE) {
            telemetry.addData("Best P / F", "%.10f / %.10f", winner.candidate.p, winner.candidate.f);
            telemetry.addData("复测通过 / 达稳档数", "%d/2 / %d/6", winner.passes, winner.settled);
            telemetry.addData("达稳档平均耗时", timeText(winner.meanSettling()));
            telemetry.addData("复测最差 RMS (1500 / 1800 / 1200)", "%.1f / %.1f / %.1f",
                    winner.rms[0], winner.rms[1], winner.rms[2]);
            telemetry.addData("三次平均分 / 基线首测分（越低越好）", "%.3f / %.3f", winner.meanScore(), baseline.score);
        } else {
            telemetry.addLine("空载，X 开始/重测，B 停止。1000 预热 → 1500 → 1800 → 1200");
            telemetry.addLine("14 组搜索，前两组各复测两次。尾窗 RMS ≤40，连续 0.3s 误差 ≤40，超调 ≤180");
            if (current != null) telemetry.addData("Candidate P / F", "%.10f / %.10f", current.p, current.f);
            telemetry.addData("Target / measured", "%.0f / %.1f", phase < 0 ? 1000 : TARGETS[Math.min(phase, TARGETS.length-1)], measured);
            if (best != null) telemetry.addData("初测最佳 P / F", "%.10f / %.10f", best.candidate.p, best.candidate.f);
            if (latest != null) telemetry.addData("上轮评分 / 达稳档数 / 最差 RMS", "%.2f / %d/3 / %.1f",
                    latest.score, latest.settled, latest.worstRms);
        }
        telemetry.addData("Elapsed (s)", state == State.IDLE ? 0 : clock.seconds() - runStart);
        telemetry.addData("Voltage", sampledVoltage);
        telemetry.addData("Trial CSV", auditFile);
        telemetry.update();
    }

    static final class Candidate {
        final double p, f; final String label;
        Candidate(double p, double f, String label) {
            if (!Double.isFinite(p) || !Double.isFinite(f) || p < 0 || p > 0.03 || f <= 0 || f > 0.001)
                throw new IllegalArgumentException("P/F 超出搜索范围");
            this.p = p; this.f = f; this.label = label;
        }
    }
    static final class Stats {
        final double duration; final boolean rising;
        double tailWeight, tailSquare, lastOutside, iae, overshoot, elapsed;
        Stats(double duration, boolean rising) { this.duration = duration; this.rising = rising; }
        void add(double time, double dt, double error) {
            elapsed = time;
            iae += Math.abs(error) * dt;
            if (Math.abs(error) > TOLERANCE) lastOutside = time;
            overshoot = Math.max(overshoot, Math.max(0, rising ? -error : error));
            double weight = Math.max(0, Math.min(time, duration) - Math.max(time - dt, duration - TAIL_SECONDS));
            tailWeight += weight; tailSquare += error * error * weight;
        }
        double rms() { return tailWeight > 0 ? Math.sqrt(tailSquare / tailWeight) : Double.POSITIVE_INFINITY; }
        PhaseResult result() {
            boolean settled = elapsed - lastOutside >= HOLD_SECONDS && rms() <= TOLERANCE
                    && tailWeight >= TAIL_SECONDS - 0.03;
            // 未达稳时只在评分中惩罚，不能把惩罚值当成实测时间。
            double timeCost = settled ? lastOutside : duration + 1;
            double score = timeCost + 2*rms()/TOLERANCE + 0.4*iae/(TOLERANCE*duration) + overshoot/180;
            return new PhaseResult(score, settled ? lastOutside : Double.NaN, rms(), overshoot, settled && overshoot <= 180);
        }
    }
    static final class PhaseResult {
        final double score, settling, rms, overshoot; final boolean qualified;
        PhaseResult(double score, double settling, double rms, double overshoot, boolean qualified) {
            this.score = score; this.settling = settling; this.rms = rms; this.overshoot = overshoot; this.qualified = qualified;
        }
    }
    static final class Trial {
        final Candidate candidate;
        final double[] rms = new double[TARGETS.length];
        double score, settlingSum, worstRms, worstOvershoot, leadError;
        int count, settled;
        boolean qualified = true, leadQualified;
        Trial(Candidate candidate) { this.candidate = candidate; }
        void include(PhaseResult p) {
            score += p.score;
            rms[count++] = p.rms;
            if (Double.isFinite(p.settling)) {
                settlingSum += p.settling;
                settled++;
            }
            worstRms = Math.max(worstRms, p.rms);
            worstOvershoot = Math.max(worstOvershoot, p.overshoot);
            qualified &= p.qualified;
        }
        double meanSettling() { return settled == 0 ? Double.NaN : settlingSum / settled; }
        void complete() {
            if (!qualified) score += 30;
            score += leadError / TOLERANCE;
            qualified &= Double.isFinite(score) && Double.isFinite(worstRms);
        }
        boolean betterThan(Trial other) {
            if (other == null) return true;
            return qualified != other.qualified ? qualified : score < other.score;
        }
    }

    static final class Finalist {
        final Candidate candidate;
        final double[] rms = new double[TARGETS.length];
        double scoreSum, settlingSum, worstRms;
        int passes, settled;

        Finalist(Trial first) {
            candidate = first.candidate;
            scoreSum = first.score;
        }

        void addRetest(Trial trial) {
            scoreSum += trial.score;
            if (trial.qualified) passes++;
            settled += trial.settled;
            settlingSum += trial.settlingSum;
            worstRms = Math.max(worstRms, trial.worstRms);
            for (int i = 0; i < rms.length; i++) rms[i] = Math.max(rms[i], trial.rms[i]);
        }

        boolean passed() { return passes == 2; }
        double meanScore() { return scoreSum / 3; }
        double meanSettling() { return settled == 0 ? Double.NaN : settlingSum / settled; }
        boolean betterThan(Finalist other) {
            if (passed() != other.passed()) return passed();
            return meanScore() < other.meanScore();
        }
    }
}
