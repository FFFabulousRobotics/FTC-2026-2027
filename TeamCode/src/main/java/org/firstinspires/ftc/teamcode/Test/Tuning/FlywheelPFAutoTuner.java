package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.*;

/** SDK setVelocity 的 P/F 搜索；I=D=0，空载测试，不绑定送球或其他机构。 */
@TeleOp(name = "Flywheel PF Auto Tuner", group = "Tuning")
public class FlywheelPFAutoTuner extends OpMode {
    static final double OLD_POWER_P = 0.0092, OLD_POWER_F = 0.00020;
    // Lynx 输出满量程为 32767；仅作等输出尺度的起点，采样/控制实现不同，仍需实测。
    static final double SEED_P = OLD_POWER_P * 32767, SEED_F = OLD_POWER_F * 32767;
    static final double LEAD_SECONDS = 1.5, PHASE_SECONDS = 1.8;
    static final double TOLERANCE = 40, HOLD_SECONDS = 0.3, TAIL_SECONDS = 0.5;
    private static final double[] TARGETS = {1500, 1800, 1200};
    private enum State { IDLE, SEARCH, VALIDATE, DONE, FAILED, STOPPED }
    private final ElapsedTime clock = new ElapsedTime();
    private DcMotorEx flywheel;
    private PIDFCoefficients original;
    private VoltageSensor battery;
    private State state = State.IDLE;
    private final Deque<Candidate> queue = new ArrayDeque<>();
    private Candidate current, winner;
    private Trial baseline, bestAny, bestQualified, latest;
    private Stats stats;
    private Trial activeTrial;
    private int stage, phase = -1, completed, validations;
    private boolean validationPassed;
    private double phaseStart, lastSample, runStart, measured, initialVoltage, sampledVoltage, lastVoltageTime;
    private double validationWorstRms, validationMeanSettling;
    private File auditFile;
    private PrintWriter audit;
    private String status = "空载测试：X 开始；B 立即停止；约 2 分钟";

    @Override public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        original = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setMotorEnable();
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (sensors.hasNext()) battery = sensors.next();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    @Override public void loop() {
        if (gamepad1.b) { finish(State.STOPPED, "B 已停止；恢复测试前 SDK PIDF"); show(); return; }
        if (gamepad1.xWasPressed() && state != State.SEARCH && state != State.VALIDATE) begin();
        if (state != State.SEARCH && state != State.VALIDATE) { show(); return; }
        double now = clock.seconds();
        if (now - lastSample < 0.01) { show(); return; }
        double dt = now - lastSample;
        lastSample = now;
        if (dt > 0.25) { finish(State.FAILED, "采样间隔超过 250ms，结果无效；请排除卡顿后重测"); show(); return; }
        measured = flywheel.getVelocity();
        if (!Double.isFinite(measured) || measured < -50 || measured > 2200) {
            finish(State.FAILED, "测速反向/异常或超过 2200 ticks/s，已停止"); show(); return;
        }
        if (now - lastVoltageTime >= 0.5) {
            sampledVoltage = voltage(); lastVoltageTime = now;
        }
        double elapsed = now - phaseStart;
        double target = phase < 0 ? 1000 : TARGETS[phase];
        flywheel.setVelocity(target);
        if (phase < 0 && elapsed > 0.8 && measured < 50) {
            finish(State.FAILED, "未读到有效正向转速，检查 flywheel 编码器/电机配置"); show(); return;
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
        queue.clear(); baseline = bestAny = bestQualified = latest = null;
        stage = completed = validations = 0; validationPassed = true;
        validationWorstRms = validationMeanSettling = 0;
        initialVoltage = Double.NaN;
        sampledVoltage = voltage();
        state = State.SEARCH;
        runStart = clock.seconds();
        try {
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            auditFile = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_trials_" + stamp + ".csv");
            audit = new PrintWriter(new OutputStreamWriter(new FileOutputStream(auditFile), StandardCharsets.UTF_8));
            audit.println("trial,label,p,f,qualified,score,mean_settling_s,worst_tail_rms,worst_directional_overshoot,lead_rms,voltage");
        } catch (IOException e) { finish(State.FAILED, "无法保存实验记录：" + e.getMessage()); return; }
        queue.add(new Candidate(SEED_P, SEED_F, "去年换算基线"));
        startNext();
    }

    private void startNext() {
        current = queue.removeFirst();
        activeTrial = new Trial(current);
        phase = -1;
        flywheel.setVelocityPIDFCoefficients(current.p, 0, 0, current.f);
        beginPhase(clock.seconds());
        status = state == State.VALIDATE ? "优胜参数复测 " + (validations + 1) + "/2" : current.label;
    }

    private void beginPhase(double now) {
        phaseStart = lastSample = now;
        double duration = phase < 0 ? LEAD_SECONDS : PHASE_SECONDS;
        // 最后一段是降速阶跃，统计反向超调（低于目标），不把正常减速当成超调。
        stats = new Stats(duration, phase < 2);
        flywheel.setVelocity(phase < 0 ? 1000 : TARGETS[phase]);
    }

    private void completeTrial() {
        latest = activeTrial;
        latest.complete();
        completed++;
        audit.printf(Locale.US, "%d,%s,%.9f,%.9f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f%n",
                completed, current.label, current.p, current.f, latest.qualified, latest.score,
                latest.meanSettling, latest.worstRms, latest.worstOvershoot, latest.leadError, sampledVoltage);
        audit.flush();
        if (audit.checkError()) { finish(State.FAILED, "实验记录写入失败，已停止"); return; }
        if (state == State.VALIDATE) {
            validations++;
            validationPassed &= latest.qualified;
            validationWorstRms = Math.max(validationWorstRms, latest.worstRms);
            validationMeanSettling += latest.meanSettling / 2;
            if (queue.isEmpty()) {
                if (!validationPassed) { finish(State.FAILED, "复测未连续通过 2/2；未覆盖上次成功参数"); return; }
                saveWinner();
                return;
            }
        } else {
            if (baseline == null) baseline = latest;
            if (bestAny == null || latest.score < bestAny.score) bestAny = latest;
            if (latest.qualified && (bestQualified == null || latest.score < bestQualified.score)) bestQualified = latest;
            if (queue.isEmpty()) nextStage();
        }
        if (!queue.isEmpty() && (state == State.SEARCH || state == State.VALIDATE)) startNext();
    }

    private void nextStage() {
        Candidate pivot = (bestQualified != null ? bestQualified : bestAny).candidate;
        switch (stage++) {
            case 0:
                for (double factor : new double[]{0.25, 0.0625, 0.015625, 0.00390625, 2})
                    queue.add(new Candidate(SEED_P * factor, SEED_F, "P 粗搜"));
                break;
            case 1:
                for (double factor : new double[]{0.85, 1.15, 1.5, 2})
                    queue.add(new Candidate(pivot.p, SEED_F * factor, "F 粗搜"));
                break;
            case 2:
                queue.add(new Candidate(pivot.p * 0.65, pivot.f, "P 精搜-"));
                queue.add(new Candidate(pivot.p * 1.35, pivot.f, "P 精搜+"));
                queue.add(new Candidate(pivot.p, pivot.f * 0.94, "F 精搜-"));
                queue.add(new Candidate(pivot.p, pivot.f * 1.06, "F 精搜+"));
                break;
            default:
                if (bestQualified == null) { finish(State.FAILED, "本次搜索没有稳定通过的 P/F；已保存所有试验，未宣称调好"); return; }
                winner = bestQualified.candidate;
                state = State.VALIDATE;
                queue.add(new Candidate(winner.p, winner.f, "复测1"));
                queue.add(new Candidate(winner.p, winner.f, "复测2"));
                break;
        }
    }

    private void saveWinner() {
        File file = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_autotune.properties");
        Properties result = new Properties();
        result.setProperty("mode", "SDK_PIDF"); result.setProperty("passed", "true");
        result.setProperty("p", Double.toString(winner.p)); result.setProperty("f", Double.toString(winner.f));
        result.setProperty("i", "0"); result.setProperty("d", "0");
        result.setProperty("validation_rms", Double.toString(validationWorstRms));
        result.setProperty("mean_settling_s", Double.toString(validationMeanSettling));
        result.setProperty("baseline_mean_settling_s", Double.toString(baseline.meanSettling));
        result.setProperty("baseline_passed", Boolean.toString(baseline.qualified));
        result.setProperty("tested_targets_ticks_s", "1500,1800,1200");
        result.setProperty("date", new Date().toString());
        File temporary = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_autotune.properties.tmp");
        try {
            try (Writer out = new OutputStreamWriter(new FileOutputStream(temporary), StandardCharsets.UTF_8)) {
                result.store(out, "SDK velocity PIDF: I=D=0; validated twice without feeding balls");
            }
            if (!temporary.renameTo(file)) throw new IOException("无法替换结果文件");
            try (PrintWriter out = new PrintWriter(new OutputStreamWriter(
                    new FileOutputStream(new File(AppUtil.FIRST_FOLDER, "flywheel_pf_autotune.txt")), StandardCharsets.UTF_8))) {
                out.printf(Locale.US, "flywheel.setVelocityPIDFCoefficients(%.9f, 0, 0, %.9f);%n", winner.p, winner.f);
                out.printf(Locale.US, "验证通过 2/2；最差稳态 RMS %.3f ticks/s；平均稳定时间 %.3f s%n", validationWorstRms, validationMeanSettling);
                out.printf(Locale.US, "去年换算基线：平均稳定时间 %.3f s；基线合格 %s%n", baseline.meanSettling, baseline.qualified);
                out.println("空载阶跃结果；需要再装球验证恢复速度。未自动修改 Shoot.java。");
            }
            String comparison = !baseline.qualified ? "基线未通过稳定验收"
                    : validationMeanSettling < baseline.meanSettling ? "平均稳定时间优于基线" : "稳定通过，但未证实比基线更快";
            finish(State.DONE, "复测 2/2 通过并保存；" + comparison);
        } catch (IOException e) { finish(State.FAILED, "结果保存失败：" + e.getMessage()); }
    }

    private double voltage() {
        double v = battery == null ? Double.NaN : battery.getVoltage();
        return Double.isFinite(v) && v > 0 ? v : Double.NaN;
    }
    private void finish(State end, String message) {
        state = end; status = message; queue.clear();
        if (flywheel != null) {
            flywheel.setVelocity(0); flywheel.setPower(0);
            if (original != null) flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
        }
        closeAudit();
    }
    private void closeAudit() { if (audit != null) { audit.close(); audit = null; } }
    @Override public void stop() { finish(State.STOPPED, "已停止，恢复原 SDK PIDF；已保存结果仍保留"); }

    private void show() {
        telemetry.addLine("只连接 flywheel；不送球。X 开始/重测，B 立即停止");
        telemetry.addLine("1000 预备 → 1500 → 1800 → 1200；P/F 搜索后复测两轮，I=D=0");
        telemetry.addLine("验收：尾窗 RMS≤40，连续 0.3s 误差≤40，方向超调≤180；1000 预稳误差≤80");
        telemetry.addData("State / trials", "%s / %d/16", state, completed);
        telemetry.addData("SDK seed P / F", "%.6f / %.6f", SEED_P, SEED_F);
        if (current != null) telemetry.addData("Candidate P / F", "%.6f / %.6f", current.p, current.f);
        telemetry.addData("Target / measured", "%.0f / %.1f", phase < 0 ? 1000 : TARGETS[Math.min(phase, TARGETS.length-1)], measured);
        telemetry.addData("Elapsed (s)", state == State.IDLE ? 0 : clock.seconds() - runStart);
        telemetry.addData("Voltage", sampledVoltage);
        if (baseline != null) telemetry.addData("Baseline settle / RMS / passed", "%.3fs / %.2f / %s", baseline.meanSettling, baseline.worstRms, baseline.qualified);
        if (latest != null) {
            telemetry.addData("Latest settle / RMS / passed", "%.3fs / %.2f / %s", latest.meanSettling, latest.worstRms, latest.qualified);
            telemetry.addData("Lead RMS / passed / overshoot", "%.1f / %s / %.1f", latest.leadError, latest.leadQualified, latest.worstOvershoot);
        }
        if (bestQualified != null) telemetry.addData("Best P / F", "%.8f / %.8f", bestQualified.candidate.p, bestQualified.candidate.f);
        telemetry.addLine(status);
        telemetry.addData("Trial CSV", auditFile);
        if (state == State.DONE) telemetry.addLine("结果：FIRST/flywheel_pf_autotune.txt；Shot Curve Fit 自动读取 .properties");
        telemetry.update();
    }

    static final class Candidate {
        final double p, f; final String label;
        Candidate(double p, double f, String label) {
            if (!Double.isFinite(p) || !Double.isFinite(f) || p < 0 || p > 2000 || f <= 0 || f > 100)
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
            double settling = settled ? lastOutside : duration + 1;
            double score = settling + 2*rms()/TOLERANCE + 0.4*iae/(TOLERANCE*duration) + overshoot/180;
            return new PhaseResult(score, settling, rms(), overshoot, settled && overshoot <= 180);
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
        double score, meanSettling, worstRms, worstOvershoot, leadError;
        boolean qualified = true, leadQualified;
        Trial(Candidate candidate) { this.candidate = candidate; }
        void include(PhaseResult p) {
            score += p.score; meanSettling += p.settling / TARGETS.length;
            worstRms = Math.max(worstRms, p.rms); worstOvershoot = Math.max(worstOvershoot, p.overshoot);
            qualified &= p.qualified;
        }
        void complete() {
            if (!qualified) score += 30;
            score += leadError / TOLERANCE;
            qualified &= Double.isFinite(score) && Double.isFinite(worstRms);
        }
    }
}
