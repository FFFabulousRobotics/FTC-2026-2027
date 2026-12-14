package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Shoot;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.*;

/**
 * 飞轮空载速度闭环调参。依次更换 SDK 的 P、F 系数，记录多个速度档的响应，再复测排名靠前的两组。
 * 使用电机控制器内置的速度环。调参期间临时改写 PIDF，正常结束或中止都会尝试恢复启动时的参数。
 *
 * <p>先理解 P 和 F。F 根据目标转速给出基础输出，P 再根据目标和实测的差补上一部分。这里让 I 和 D 保持零。
 * 这个程序只接飞轮，按 X 才开始，按 B 停止。测试目标是空载速度响应，不能代替带球验证。
 *
 * <p>读代码时按一次实验的顺序走
 *   begin() 备份当前控制参数并创建 CSV → startNext() 写入一组候选，再读回来核对。
 *   beginPhase() 先预热，再依次切换三个速度。Stats 管一个速度档，Trial 管一组参数跑完的所有档。
 *   completeTrial() 比较成绩 → nextStage() 继续搜索 → Finalist 统计前两名各自的两次复测。
 *
 * <p>怎么看分数？转速第一次碰到目标后可能又掉出去，所以还要看在容差内保持了多久。
 * RMS 是均方根误差，大的波动会让它明显变大。程序还统计超调和整段误差，优先比较是否合格，再比分数。
 * 如果电压重试，去 CSV 看同一组预热后的电压差。异常中止时先看 status，别把未完成的候选当成最终参数。
 *
 * <p>结果在 FIRST 目录，candidate 表示没有通过全部验收。结束会恢复原始参数。
 * 要核对正式程序实际使用的数值，读 Shoot.initFlywheel；实验输出的文件不会自动替换源码。
 *
 * 整个搜索过程固定 I、D 为零，只比较 P、F 两项。
 */
@TeleOp(name = "Flywheel PF Auto Tuner", group = "Tuning")
public class FlywheelPFAutoTuner extends OpMode {
    // 第一版的功率系数按 Lynx 输出量程换算，仅作为搜索起点。
    // SDK 量程下的搜索起点，P 修正速度误差，F 提供与目标速度成比例的前馈
    static final double SEED_P = 0.0092 * 32767, SEED_F = 0.00020 * 32767;
    // 每组正式变速前的预热目标（ticks/s）
    private static final double WARMUP = 1000;
    // 相对首个有效预热电压允许的最大差值（伏）
    private static final double VOLTAGE_LIMIT = 0.8;
    // 同一候选因电压问题可追加的预热次数
    private static final int MAX_VOLTAGE_RETRIES = 2;
    // 预热与每一正式速度档的采样秒数
    static final double LEAD_SECONDS = 1.5, PHASE_SECONDS = 1.8;
    // 误差带宽（ticks/s）、连续保持时间与尾段统计窗口（秒）
    static final double TOLERANCE = 40, HOLD_SECONDS = 0.3, TAIL_SECONDS = 0.5;
    // 按顺序试验的三个速度目标，最后一次为降速
    private static final double[] TARGETS = {1500, 1800, 1200};
    // 分开表示待机、搜索、复测、通过、仅供参考、异常和手动中止
    private enum State { IDLE, SEARCH, VALIDATE, DONE, CANDIDATE, FAILED, STOPPED }
    // 统计采样间隔、阶段时长及总时间的统一时钟
    private final ElapsedTime clock = new ElapsedTime();
    // 接收 SDK 速度和 PIDF 指令的飞轮电机
    private DcMotorEx flywheel;
    // 试验前备份的完整控制系数，恢复后清空
    private PIDFCoefficients original;
    // 从硬件列表取到的第一只电压传感器
    private VoltageSensor battery;
    // 当前调参流程阶段
    private State state = State.IDLE;
    // 等待试验的参数组合，按照加入顺序取出
    private final Deque<Candidate> queue = new ArrayDeque<>();
    // 当前已写入电机控制器的候选组合
    private Candidate current;
    // 基线、第一名、第二名及最新完成的单次试验
    private Trial baseline, best, second, latest;
    // 正在复测的组合与当前胜出组合
    private Finalist finalist, winner;
    // 仅当前速度档的误差统计器
    private Stats stats;
    // 当前参数组合从预热到各档位的累计结果
    private Trial activeTrial;
    // 搜索阶段、速度档、已完成组数、已复测次数和本组电压重试次数
    private int stage, phase = -1, completed, validations, voltageRetries;
    // 阶段开始、上次采样及整轮起点为秒，measured 为转速，电压基准和采样值为伏，末项记录采压时刻
    private double phaseStart, lastSample, runStart, measured, initialVoltage, sampledVoltage, lastVoltageTime;
    // 本轮完整 CSV 记录的位置
    private File auditFile;
    // 每组结束及异常事件使用的文件输出流
    private PrintWriter audit;
    // 驾驶站操作提示、进度或失败原因
    private String status = "空载测试：X 开始；B 立即停止；约 2 分钟";

    /** 绑定飞轮和可用的电压传感器，初始化驾驶站刷新频率。 */
    @Override public void init() {
        flywheel = Shoot.initFlywheel(hardwareMap);
        // 电压设备迭代器，空列表时由后续有效性检查处理
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (sensors.hasNext()) battery = sensors.next();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    /** 处理 X 开始和 B 停止，按有效采样间隔累计误差，到时切换速度档或候选组。 */
    @Override public void loop() {
        // 按键边沿只允许在非搜索、非复测阶段重新开始
        boolean start = gamepad1.xWasPressed();
        if (gamepad1.b) { finish(State.STOPPED, "B 已停止"); show(); return; }
        if (start && state != State.SEARCH && state != State.VALIDATE) begin();
        if (state != State.SEARCH && state != State.VALIDATE) { show(); return; }
        // 当前采样时刻（秒）
        double now = clock.seconds();
        // 与上一有效样本的间隔，用于时间加权和识别卡顿
        double dt = now - lastSample;
        if (dt > 0.25) { finish(State.FAILED, "采样间隔超过 250ms，结果无效；请排除卡顿后重测"); show(); return; }
        if (dt < 0.01) { show(); return; }
        lastSample = now;
        measured = flywheel.getVelocity();
        if (!Double.isFinite(measured) || measured < -50 || measured > 2200) {
            finish(State.FAILED, "测速反向、异常或超过 2200 ticks/s，已停止"); show(); return;
        }
        // 本档位经过的时间，不含前一个速度档
        double elapsed = now - phaseStart;
        // 负下标代表预热，其他下标对应正式目标
        double target = phase < 0 ? WARMUP : TARGETS[phase];
        if (elapsed > 0.8 && measured < 50) {
            finish(State.FAILED, "未读到有效转速，检查 flywheel 编码器/电机配置"); show(); return;
        }
        if (now - lastVoltageTime >= 0.5) {
            sampledVoltage = voltage(); lastVoltageTime = now;
        }
        stats.add(elapsed, dt, target - measured);
        if (elapsed >= (phase < 0 ? LEAD_SECONDS : PHASE_SECONDS)) {
            if (phase < 0) {
                activeTrial.leadError = stats.rms();
                activeTrial.leadQualified = stats.rms() <= 80 && Math.abs(target - measured) <= 80;
                activeTrial.qualified = activeTrial.leadQualified;
                if (!checkWarmupVoltage()) { show(); return; }
            } else activeTrial.include(stats.result());
            phase++;
            if (phase >= TARGETS.length) completeTrial();
            else beginPhase();
        }
        show();
    }

    /** 清除上一轮状态，备份设备参数，建立本次 CSV 并先运行基线。 */
    private void begin() {
        closeAudit();
        queue.clear();
        current = null;
        baseline = best = second = latest = null;
        finalist = winner = null;
        stage = completed = validations = 0;
        initialVoltage = Double.NaN;
        sampledVoltage = voltage();
        state = State.SEARCH;
        runStart = lastVoltageTime = clock.seconds();
        try {
            original = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (UnsupportedOperationException e) {
            finish(State.FAILED, "无法读取原 SDK PIDF，未开始测试");
            return;
        }
        try {
            // 本地时间戳用于区分多次调参记录
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new Date());
            auditFile = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_trials_sdk_" + stamp + ".csv");
            audit = new PrintWriter(new OutputStreamWriter(new FileOutputStream(auditFile), StandardCharsets.UTF_8));
            audit.println("trial,label,p,f,qualified,score,mean_settled_only_s,worst_tail_rms,worst_directional_overshoot,lead_rms,voltage,settled_count,rms_1500,rms_1800,rms_1200,event,retries,baseline_v,reason");
        } catch (IOException e) { finish(State.FAILED, "无法保存实验记录：" + e.getMessage()); return; }
        queue.add(new Candidate(SEED_P, SEED_F, "SDK 换算基线"));
        startNext();
    }

    /** 取出下一组 P、F，写入后立即回读确认，再进入预热。 */
    private void startNext() {
        current = queue.removeFirst();
        voltageRetries = 0;
        activeTrial = new Trial(current);
        phase = -1;
        try {
            flywheel.setVelocityPIDFCoefficients(current.p, 0, 0, current.f);
            // 控制器实际接受的系数，连同应为零的 I、D 一起核对
            PIDFCoefficients actual = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            if (!(Math.abs(actual.p - current.p) < 0.001 && Math.abs(actual.f - current.f) < 0.001
                    && actual.i == 0 && actual.d == 0)) {
                finish(State.FAILED, "SDK PIDF 回读不一致，已停止");
                return;
            }
        } catch (UnsupportedOperationException e) {
            finish(State.FAILED, "电机控制器不支持 SDK PIDF");
            return;
        }
        beginPhase();
        status = state == State.VALIDATE ? "前两组复测 " + (validations + 1) + "/4" : current.label;
    }

    /** 下发当前档位目标，重置阶段计时并创建独立统计器。 */
    private void beginPhase() {
        flywheel.setVelocity(phase < 0 ? WARMUP : TARGETS[phase]);
        phaseStart = lastSample = clock.seconds();
        // 预热和正式档位的时间窗口各自配置
        double duration = phase < 0 ? LEAD_SECONDS : PHASE_SECONDS;
        // 最后一段是降速阶跃，统计反向超调（低于目标），不把正常减速当成超调。
        stats = new Stats(duration, phase < 2);
    }

    /**
     * 仅在 1000 ticks/s 预热结束时比较。重试保留当前 PIDF、搜索队列和已完成的成绩。
     * 在预热结束时检查电压可比性。返回假时已重启当前组或终止流程，调用方不再推进档位。
     */
    private boolean checkWarmupVoltage() {
        sampledVoltage = voltage();
        // 记录本次无法继续比较的原因
        String reason;
        if (!Double.isFinite(sampledVoltage)) {
            reason = "电压读数无效";
        } else if (!activeTrial.leadQualified) {
            // 原本未稳速的候选仍按原规则评分。发生电压异常后，必须重新稳速才能确认恢复。
            if (voltageRetries == 0) return true;
            reason = "预热未稳，无法确认电压恢复";
        } else {
            if (!Double.isFinite(initialVoltage)) initialVoltage = sampledVoltage;
            // 当前电压减首次有效预热电压，正负偏差均按绝对值判断
            double delta = sampledVoltage - initialVoltage;
            if (Math.abs(delta) <= VOLTAGE_LIMIT + 1e-9) {
                if (voltageRetries > 0) status = "电压已恢复，继续当前组";
                return true;
            }
            reason = String.format(Locale.US, "电压偏差 %+.3f V", delta);
        }
        if (voltageRetries >= MAX_VOLTAGE_RETRIES) {
            finish(State.FAILED, reason + "，连续三次未通过，已停止");
            return false;
        }
        voltageRetries++;
        status = reason + "，重测当前组 " + voltageRetries + "/" + MAX_VOLTAGE_RETRIES;
        logEvent("RETRY", reason);
        if (audit.checkError()) {
            finish(State.FAILED, "实验记录写入失败，已停止");
            return false;
        }
        activeTrial = new Trial(current);
        beginPhase();
        return false;
    }

    /** 将 event 和 reason 写入同一份试验记录，保留重试现场。 */
    private void logEvent(String event, String reason) {
        audit.printf(Locale.US, "%d,%s,%.9f,%.9f,,,,,,,%.3f,,,,,%s,%d,%.3f,\"%s\"%n",
                completed + 1, current.label, current.p, current.f, sampledVoltage,
                event, voltageRetries, initialVoltage, reason.replace("\"", "\"\""));
        audit.flush();
    }

    /** 汇总各档并写入 CSV。搜索阶段维护前两名，复测阶段每组再试两次后比较。 */
    private void completeTrial() {
        latest = activeTrial;
        latest.complete();
        completed++;
        audit.printf(Locale.US, "%d,%s,%.9f,%.9f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%d,%.3f,%.3f,%.3f,COMPLETE,%d,%.3f,%n",
                completed, current.label, current.p, current.f, latest.qualified, latest.score,
                latest.meanSettling(), latest.worstRms, latest.worstOvershoot, latest.leadError, sampledVoltage,
                latest.settled, latest.rms[0], latest.rms[1], latest.rms[2], voltageRetries, initialVoltage);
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
                stopAndRestore();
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

    /** 按当前最优值依次安排 P 粗搜、F 粗搜、局部精搜和前两名复测。 */
    private void nextStage() {
        // 从已完成组合中取最佳参数作为下一批的参考
        Candidate pivot = best.candidate;
        switch (stage++) {
            case 0:
                // 保持 F 不变，按比例改变初始 P
                for (double factor : new double[]{0.25, 0.0625, 0.015625, 0.00390625, 2})
                    queue.add(new Candidate(SEED_P * factor, SEED_F, "P 粗搜"));
                break;
            case 1:
                // 固定已选 P，按初始 F 的倍数生成下一批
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
                state = State.VALIDATE;
                queueRetests(best);
        }
    }

    /** 给 trial 的参数增加两次独立复测任务。 */
    private void queueRetests(Trial trial) {
        finalist = new Finalist(trial);
        // 复制相同 P 和 F，只改变本次试验标签
        Candidate c = trial.candidate;
        queue.add(new Candidate(c.p, c.f, "复测1"));
        queue.add(new Candidate(c.p, c.f, "复测2"));
    }

    /** 区分正式通过和候选结果，保存属性文件与可读摘要，不覆盖正式源代码。 */
    private void saveWinner() {
        // 两次复测是否全部通过
        boolean passed = winner.passed();
        // 用文件名前缀区分已验收结果和参考候选
        String name = passed ? "flywheel_pf_autotune" : "flywheel_pf_candidate";
        // 胜出组合的 P、F 值
        Candidate c = winner.candidate;
        // 可供程序读取的参数、分数与测试条件
        Properties result = new Properties();
        result.setProperty("mode", "SDK_PIDF");
        result.setProperty("i", "0");
        result.setProperty("d", "0");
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
        // 最终的属性文件路径
        File file = new File(AppUtil.FIRST_FOLDER, name + ".properties");
        // 先写入临时文件再替换结果，减少留下半份数据的机会
        File temporary = new File(AppUtil.FIRST_FOLDER, name + ".properties.tmp");
        try {
            // 用 UTF-8 保存属性并在改名前关闭文件
            try (Writer out = new OutputStreamWriter(new FileOutputStream(temporary), StandardCharsets.UTF_8)) {
                result.store(out, "SDK velocity PIDF, no load, see passed for validation status");
            }
            if (!temporary.renameTo(file)) throw new IOException("无法替换结果文件");
            // 另存一份可直接查看的文本报告
            try (PrintWriter out = new PrintWriter(new OutputStreamWriter(
                    new FileOutputStream(new File(AppUtil.FIRST_FOLDER, name + ".txt")), StandardCharsets.UTF_8))) {
                out.println(passed ? "两轮复测通过" : "仅供参考，未通过两轮复测，不覆盖已验收参数");
                out.printf(Locale.US, "flywheel.setVelocityPIDFCoefficients(%.9f, 0, 0, %.9f);%n", c.p, c.f);
                out.printf(Locale.US, "复测通过 %d/2，最差尾窗 RMS %.2f ticks/s，达稳 %d/6，达稳档平均耗时 %s%n",
                        winner.passes, winner.worstRms, winner.settled, timeText(winner.meanSettling()));
                out.printf(Locale.US, "三次平均评分 %.3f，基线首测 %.3f，越低越好%n", winner.meanScore(), baseline.score);
                if (out.checkError()) throw new IOException("结果文本写入失败");
            }
            finish(passed ? State.DONE : State.CANDIDATE,
                    (passed ? "复测通过，" : "未通过验收，仅供参考，") + "见 FIRST/" + name + ".txt");
        } catch (IOException e) { finish(State.FAILED, "结果保存失败：" + e.getMessage()); }
    }

    /** 将稳定时间格式化为秒，非有限值显示未达稳。 */
    private static String timeText(double seconds) {
        return Double.isFinite(seconds) ? String.format(Locale.US, "%.3f s", seconds) : "未达稳";
    }

    /** 返回有效电池电压（伏），设备缺失或读数无效时返回 NaN。 */
    private double voltage() {
        // 本次传感器原始电压
        double v = battery == null ? Double.NaN : battery.getVoltage();
        return Double.isFinite(v) && v > 0 ? v : Double.NaN;
    }
    /** 停止速度指令并恢复备份系数，已恢复过则直接返回。 */
    private void stopAndRestore() {
        if (original == null) return;
        flywheel.setVelocity(0);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
        original = null;
    }
    /** 记录结束状态与提示，清空待测队列，恢复电机并关闭记录。 */
    private void finish(State end, String message) {
        state = end; status = message; queue.clear();
        try {
            stopAndRestore();
        } finally {
            if (audit != null && current != null && (end == State.FAILED || end == State.STOPPED)) {
                logEvent(end.name(), message);
            }
            closeAudit();
        }
    }
    /** 释放 CSV 输出流，清除旧引用。 */
    private void closeAudit() { if (audit != null) { audit.close(); audit = null; } }
    /** 响应驾驶站停止请求，结束当前试验。 */
    @Override public void stop() { finish(State.STOPPED, "已停止，已保存结果仍保留"); }

    /** 分别显示进行中的目标、实测值和最终复测统计。 */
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
            telemetry.addData("SDK seed P / F", "%.6f / %.6f", SEED_P, SEED_F);
            if (current != null) telemetry.addData("Candidate P / F", "%.6f / %.6f", current.p, current.f);
            // 已停止测试时显示零，运行时区分预热和正式档位
            double target = original == null ? 0 : phase < 0 ? WARMUP : TARGETS[phase];
            telemetry.addData("Target / measured", "%.0f / %.1f", target, measured);
            if (best != null) telemetry.addData("初测最佳 P / F", "%.10f / %.10f", best.candidate.p, best.candidate.f);
            if (latest != null) telemetry.addData("上轮评分 / 达稳档数 / 最差 RMS", "%.2f / %d/3 / %.1f",
                    latest.score, latest.settled, latest.worstRms);
        }
        telemetry.addData("Elapsed (s)", state == State.IDLE ? 0 : clock.seconds() - runStart);
        telemetry.addData("Voltage / baseline (V)", "%.3f / %.3f", sampledVoltage, initialVoltage);
        telemetry.addData("Trial CSV", auditFile);
        telemetry.update();
    }

    /** 一组待写入的控制器参数，标签用于标明其来源。 */
    static final class Candidate {
        // 比例增益、前馈增益和试验标签
        final double p, f; final String label;
        /** 验证系数均有限且落在本次搜索区间，再保存组合。 */
        Candidate(double p, double f, String label) {
            if (!Double.isFinite(p) || !Double.isFinite(f) || p < 0 || p > 2000 || f <= 0 || f > 100)
                throw new IllegalArgumentException("P/F 超出搜索范围");
            this.p = p; this.f = f; this.label = label;
        }
    }
    /** 对单个速度档连续采样，分开统计全过程误差与末段稳定程度。 */
    static final class Stats {
        // 计划时长（秒）和是否为升速过程，升降速的超调方向相反
        final double duration; final boolean rising;
        // 末段权重及误差平方积分、最后越界时刻、绝对误差积分、峰值超调和已用秒数
        double tailWeight, tailSquare, lastOutside, iae, overshoot, elapsed;
        /** 为指定时长和速度变化方向创建空统计。 */
        Stats(double duration, boolean rising) { this.duration = duration; this.rising = rising; }
        /** 按间隔 dt 累积目标减实测的误差，time 为本阶段经过的秒数。 */
        void add(double time, double dt, double error) {
            elapsed = time;
            iae += Math.abs(error) * dt;
            if (Math.abs(error) > TOLERANCE) lastOutside = time;
            overshoot = Math.max(overshoot, Math.max(0, rising ? -error : error));
            // 当前样本代表的时间片与末段窗口的重叠秒数
            double weight = Math.max(0, Math.min(time, duration) - Math.max(time - dt, duration - TAIL_SECONDS));
            tailWeight += weight; tailSquare += error * error * weight;
        }
        /** 返回末段按时间加权的均方根误差，无有效样本时返回正无穷。 */
        double rms() { return tailWeight > 0 ? Math.sqrt(tailSquare / tailWeight) : Double.POSITIVE_INFINITY; }
        /** 同时检查保持时长、末段误差和覆盖时间，返回本档评分。 */
        PhaseResult result() {
            // 只有连续处于容差内且末段样本足够时才记作达稳
            boolean settled = elapsed - lastOutside >= HOLD_SECONDS && rms() <= TOLERANCE
                    && tailWeight >= TAIL_SECONDS - 0.03;
            // 未达稳时只在评分中惩罚，不能把惩罚值当成实测时间。
            // 未达稳时给出高于整段时长的时间代价
            double timeCost = settled ? lastOutside : duration + 1;
            // 综合时间、尾差、全过程误差和超调的代价，越小越好
            double score = timeCost + 2*rms()/TOLERANCE + 0.4*iae/(TOLERANCE*duration) + overshoot/180;
            return new PhaseResult(score, settled ? lastOutside : Double.NaN, rms(), overshoot, settled && overshoot <= 180);
        }
    }
    /** 一个速度档结束后的只读结果。 */
    static final class PhaseResult {
        // 综合代价、达稳时间、末段均方根误差、最大超调和是否通过
        final double score, settling, rms, overshoot; final boolean qualified;
        /** 保存本档统计，未达稳的 settling 用 NaN 表示。 */
        PhaseResult(double score, double settling, double rms, double overshoot, boolean qualified) {
            this.score = score; this.settling = settling; this.rms = rms; this.overshoot = overshoot; this.qualified = qualified;
        }
    }
    /** 同一组系数的一次完整试验，包含预热和三个正式速度档。 */
    static final class Trial {
        // 此次试验使用的参数
        final Candidate candidate;
        // 按目标速度顺序存放末段误差
        final double[] rms = new double[TARGETS.length];
        // 累计分数、达稳时间合计、最差末段误差、最大超调和预热误差
        double score, settlingSum, worstRms, worstOvershoot, leadError;
        // 已记录的档数和其中达稳的档数
        int count, settled;
        // 全组是否通过以及预热是否单独通过
        boolean qualified = true, leadQualified;
        /** 关联本组候选，后续按速度顺序填入结果。 */
        Trial(Candidate candidate) { this.candidate = candidate; }
        /** 合并一个正式档位 p，仅把有效稳定时间计入平均值。 */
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
        /** 返回达稳档位的平均秒数，无达稳档时返回 NaN。 */
        double meanSettling() { return settled == 0 ? Double.NaN : settlingSum / settled; }
        /** 加入未通过惩罚和预热误差，排除非有限评分。 */
        void complete() {
            if (!qualified) score += 30;
            score += leadError / TOLERANCE;
            qualified &= Double.isFinite(score) && Double.isFinite(worstRms);
        }
        /** 先比较是否合格，再选择综合代价更低的一组。 */
        boolean betterThan(Trial other) {
            if (other == null) return true;
            return qualified != other.qualified ? qualified : score < other.score;
        }
    }

    /** 汇总同一候选的首次试验与两次复测，用重复结果判断表现。 */
    static final class Finalist {
        // 参与复测的原始系数
        final Candidate candidate;
        // 各档两次复测中的较大末段误差
        final double[] rms = new double[TARGETS.length];
        // 三轮总分、复测达稳耗时合计与复测最差误差
        double scoreSum, settlingSum, worstRms;
        // 通过的复测次数和复测期间达稳的档位数
        int passes, settled;

        /** 首次成绩计入总分，复测次数从零开始。 */
        Finalist(Trial first) {
            candidate = first.candidate;
            scoreSum = first.score;
        }

        /** 合并一次复测，逐档更新较大的误差并累计通过次数。 */
        void addRetest(Trial trial) {
            scoreSum += trial.score;
            if (trial.qualified) passes++;
            settled += trial.settled;
            settlingSum += trial.settlingSum;
            worstRms = Math.max(worstRms, trial.worstRms);
            for (int i = 0; i < rms.length; i++) rms[i] = Math.max(rms[i], trial.rms[i]);
        }

        /** 仅两次复测均通过时返回真。 */
        boolean passed() { return passes == 2; }
        /** 返回首次和两次复测的平均分。 */
        double meanScore() { return scoreSum / 3; }
        /** 仅对复测中达稳的档位取平均时间（秒）。 */
        double meanSettling() { return settled == 0 ? Double.NaN : settlingSum / settled; }
        /** 优先选择通过复测的组合，两组状态相同时比较平均分。 */
        boolean betterThan(Finalist other) {
            if (passed() != other.passed()) return passed();
            return meanScore() < other.meanScore();
        }
    }
}
