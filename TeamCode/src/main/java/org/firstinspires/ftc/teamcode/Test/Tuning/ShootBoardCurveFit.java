package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.*;

/** 人工确认命中点，分别最小二乘拟合距离->ticks/s、距离->背板位置。 */
@Configurable
@TeleOp(name = "Shoot Board Curve Fit", group = "Tuning")
public class ShootBoardCurveFit extends OpMode {
    public static double DISTANCE_IN = 20, TARGET_TICKS_S = 1500;
    public static double SDK_P = 0.0092 * 32767, SDK_F = 0.00020 * 32767;
    private static final double MAX_SPEED = 1900, CLOSED = 0, OPEN = 0.3;
    private final ElapsedTime clock = new ElapsedTime();
    private DcMotorEx flywheel, intake, trans;
    private ServoImplEx board, gate;
    private PIDFCoefficients original;
    private double boardPosition, stableSince = -1, shotStart = -1;
    private double lastTarget = -1, appliedP = Double.NaN, appliedF = Double.NaN;
    private boolean enabled, boardKnown, previousFit, previousUndo;
    private String status = "先调到反复命中，再记录";
    private File pointsFile, fitFile;
    final List<Sample> points = new ArrayList<>();
    private List<Sample> undo;
    private Model model;

    @Override public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        original = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setMotorEnable();
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake = hardwareMap.get(DcMotorEx.class, "INTAKE");
        trans = hardwareMap.get(DcMotorEx.class, "TRANS");
        for (DcMotorEx motor : new DcMotorEx[]{intake, trans}) {
            motor.setMotorEnable(); motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        gate = hardwareMap.get(ServoImplEx.class, "gate");
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gate.setDirection(Servo.Direction.FORWARD);
        gate.setPosition(CLOSED); gate.setPwmEnable();
        board = hardwareMap.get(ServoImplEx.class, "board");
        board.setPwmRange(new PwmControl.PwmRange(500, 2500));
        board.setDirection(Servo.Direction.FORWARD);
        double old = board.getPosition();
        boardKnown = Double.isFinite(old) && old >= 0 && old <= 1;
        boardPosition = boardKnown ? old : 0.399; // 只作按键基准，不初始化背板位置。
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        pointsFile = new File(AppUtil.FIRST_FOLDER, "shot_points_" + stamp + ".csv");
        fitFile = new File(AppUtil.FIRST_FOLDER, "shot_fit_" + stamp + ".txt");
        loadPf();
        telemetry.setMsTransmissionInterval(100);
        show();
    }

    private void loadPf() {
        File file = new File(AppUtil.FIRST_FOLDER, "flywheel_pf_autotune.properties");
        if (!file.isFile()) { status = "未找到已验收 PF，使用去年换算初值；建议先自动调参"; return; }
        try (Reader reader = new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8)) {
            Properties p = new Properties(); p.load(reader);
            double kp = Double.parseDouble(p.getProperty("p", "NaN"));
            double kf = Double.parseDouble(p.getProperty("f", "NaN"));
            if (!"SDK_PIDF".equals(p.getProperty("mode")) || !"true".equals(p.getProperty("passed"))
                    || !Double.isFinite(kp) || !Double.isFinite(kf) || kp < 0 || kf <= 0 || kp > 2000 || kf > 100)
                throw new IllegalArgumentException("PF 文件未通过验证或格式无效");
            SDK_P = kp; SDK_F = kf;
            status = "已载入飞轮自动调参通过的 SDK P/F";
        } catch (IOException | IllegalArgumentException e) { status = "PF 文件读取失败：" + e.getMessage(); }
    }

    @Override public void start() { clock.reset(); }
    @Override public void loop() {
        double now = clock.seconds();
        boolean fitEdge = gamepad1.start && !previousFit;
        boolean undoEdge = gamepad1.back && !previousUndo;
        previousFit = gamepad1.start; previousUndo = gamepad1.back;
        if (gamepad1.b) {
            enabled = false; cancelShot(); stableSince = -1;
            flywheel.setVelocity(0); flywheel.setPower(0); show(); return;
        }
        if (shotStart < 0) {
            TARGET_TICKS_S = bounded(TARGET_TICKS_S + 20 * ((gamepad1.dpadUpWasPressed() ? 1 : 0)
                    - (gamepad1.dpadDownWasPressed() ? 1 : 0)), 0, MAX_SPEED, 1500);
            DISTANCE_IN = bounded(DISTANCE_IN + (gamepad1.yWasPressed() ? 1 : 0)
                    - (gamepad1.aWasPressed() ? 1 : 0), 1, 150, 20);
            int boardStep = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
            if (boardStep != 0) {
                boardPosition = Range.clip(boardPosition + 0.005 * boardStep, 0, 1);
                board.setPosition(boardPosition); board.setPwmEnable(); boardKnown = true;
            }
            if (Double.isFinite(SDK_P) && Double.isFinite(SDK_F) && SDK_P >= 0 && SDK_P <= 2000 && SDK_F > 0 && SDK_F <= 100
                    && (SDK_P != appliedP || SDK_F != appliedF)) {
                flywheel.setVelocityPIDFCoefficients(SDK_P, 0, 0, SDK_F);
                appliedP = SDK_P; appliedF = SDK_F; stableSince = -1;
            }
        }
        if (gamepad1.xWasPressed()) { enabled = !enabled; if (!enabled) cancelShot(); }
        double measured = flywheel.getVelocity();
        if (!Double.isFinite(measured) || measured < -50 || measured > 2200) {
            enabled = false; cancelShot(); status = "测速异常或超速，B 停止并检查编码器";
        }
        double target = enabled && Double.isFinite(appliedP) ? TARGET_TICKS_S : 0;
        flywheel.setVelocity(target);
        if (target <= 0) flywheel.setPower(0);
        if (target != lastTarget || !boardKnown || Math.abs(measured - target) > 40 || target < 400) stableSince = -1;
        else if (stableSince < 0) stableSince = now;
        lastTarget = target;
        boolean ready = stableSince >= 0 && now - stableSince >= 0.4;
        if (gamepad1.left_bumper) {
            cancelShot(); feed(-1);
        } else {
            if (gamepad1.rightTriggerWasPressed() && shotStart < 0) {
                if (ready) { shotStart = now; gate.setPosition(OPEN); }
                else status = "未稳速或背板位置未知，暂不送球";
            }
            if (shotStart >= 0) {
                if (now - shotStart >= 0.55) cancelShot();
                else feed(now - shotStart >= 0.2 ? 1 : 0);
            } else feed(gamepad1.left_trigger_pressed ? 1 : 0);
        }
        if (gamepad1.rightBumperWasPressed()) {
            if (!ready || shotStart >= 0) status = "稳速并确认反复命中后，再按 R1 记录";
            else {
                undo = new ArrayList<>(points);
                points.removeIf(s -> Math.abs(s.distance - DISTANCE_IN) < 0.25);
                points.add(new Sample(DISTANCE_IN, TARGET_TICKS_S, boardPosition));
                model = null; savePoints();
            }
        }
        if (undoEdge && undo != null && shotStart < 0) {
            points.clear(); points.addAll(undo); undo = null; model = null; savePoints();
        }
        if (fitEdge && shotStart < 0) fitAndSave();
        show();
    }

    private static double bounded(double x, double min, double max, double fallback) {
        return Double.isFinite(x) ? Range.clip(x, min, max) : fallback;
    }
    private void feed(double power) { intake.setPower(power); trans.setPower(power); }
    private void cancelShot() { shotStart = -1; feed(0); gate.setPosition(CLOSED); }

    private void savePoints() {
        try (PrintWriter out = writer(pointsFile)) {
            out.println("distance_in,target_ticks_s,board_position");
            List<Sample> sorted = new ArrayList<>(points);
            sorted.sort(Comparator.comparingDouble(s -> s.distance));
            for (Sample s : sorted) out.printf(Locale.US, "%.6f,%.6f,%.6f%n", s.distance, s.velocity, s.board);
            status = "已保存 " + points.size() + " 个命中点；START 拟合";
        } catch (IOException e) { status = "保存失败：" + e.getMessage(); }
    }

    private void fitAndSave() {
        if (points.size() < 4) { status = "至少采 4 个不同距离的命中点，建议覆盖 20/45/70/100 英寸"; return; }
        try {
            model = Model.fit(points);
            for (int i = 0; i <= 100; i++) {
                double u = -1 + i * 0.02;
                double v = Model.value(model.velocity, u), b = Model.value(model.board, u);
                if (v < 0 || v > MAX_SPEED || b < 0 || b > 1)
                    throw new IllegalArgumentException("二次曲线在实测区间越界，请增加中间标定点后重拟合");
            }
            try (PrintWriter out = writer(fitFile)) {
                out.println("二次最小二乘；只在实测区间使用，边界外先夹紧 distance。");
                out.printf(Locale.US, "RMS: shoot=%.6f ticks/s, board=%.6f%n", model.rmsVelocity, model.rmsBoard);
                out.printf(Locale.US, "double d = Range.clip(distance, %.8f, %.8f);%n", model.min, model.max);
                out.printf(Locale.US, "double u = (d - %.10f) / %.10f;%n", model.center, model.scale);
                out.printf(Locale.US, "double targetVelocity = Range.clip(%.12g + %.12g*u + %.12g*u*u, 0, 1900);%n", model.velocity[0], model.velocity[1], model.velocity[2]);
                out.printf(Locale.US, "double boardPosition = Range.clip(%.12g + %.12g*u + %.12g*u*u, 0, 1);%n", model.board[0], model.board[1], model.board[2]);
                out.println("原始命中点：");
                for (Sample s : points) out.printf(Locale.US, "{%.6f, %.6f, %.6f},%n", s.distance, s.velocity, s.board);
            }
            status = "两条曲线已保存；检查 RMS 和原始命中点后再写入正式程序";
        } catch (IOException | IllegalArgumentException e) { model = null; status = "拟合失败：" + e.getMessage(); }
    }
    private static PrintWriter writer(File file) throws IOException {
        return new PrintWriter(new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8));
    }

    private void show() {
        telemetry.addLine("X 飞轮开关；B 全停；L2 吸取；L1 吐球；R2 稳速后发射");
        telemetry.addLine("↑/↓ ticks ±20；→/← board ±0.005；Y/A 距离 ±1 inch");
        telemetry.addLine("确认反复命中后 R1 记点；BACK 撤销上一笔；START 拟合并导出");
        telemetry.addData("Distance (手动实测 inch)", DISTANCE_IN);
        telemetry.addData("Target / actual ticks/s", "%.0f / %.1f", TARGET_TICKS_S, flywheel.getVelocity());
        telemetry.addData("Board / known", "%.3f / %s", boardPosition, boardKnown);
        telemetry.addData("SDK P / F (I=D=0)", "%.6f / %.6f", appliedP, appliedF);
        telemetry.addData("Points / flywheel", "%d / %s", points.size(), enabled ? "ON" : "OFF");
        if (model != null) {
            telemetry.addData("Fit range inch", "%.1f .. %.1f", model.min, model.max);
            telemetry.addData("Fit RMS shoot / board", "%.3f / %.6f", model.rmsVelocity, model.rmsBoard);
        }
        telemetry.addLine(status);
        telemetry.addData("Points file", pointsFile);
        telemetry.addData("Fit file", fitFile);
        telemetry.update();
    }

    @Override public void stop() {
        if (intake != null) intake.setPower(0);
        if (trans != null) trans.setPower(0);
        if (gate != null) gate.setPosition(CLOSED);
        if (flywheel != null) {
            flywheel.setVelocity(0); flywheel.setPower(0);
            if (original != null) flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
        }
    }

    static final class Sample {
        final double distance, velocity, board;
        Sample(double distance, double velocity, double board) { this.distance = distance; this.velocity = velocity; this.board = board; }
    }
    static final class Model {
        double min, max, center, scale, rmsVelocity, rmsBoard;
        double[] velocity, board;
        static Model fit(List<Sample> samples) {
            if (samples.size() < 4) throw new IllegalArgumentException("至少 4 点");
            Model m = new Model();
            m.min = Double.POSITIVE_INFINITY; m.max = Double.NEGATIVE_INFINITY;
            for (Sample s : samples) {
                if (!Double.isFinite(s.distance) || !Double.isFinite(s.velocity) || !Double.isFinite(s.board))
                    throw new IllegalArgumentException("数据包含非有限数");
                m.min = Math.min(m.min, s.distance); m.max = Math.max(m.max, s.distance);
            }
            m.center = (m.min + m.max) / 2; m.scale = (m.max - m.min) / 2;
            if (m.scale < 1) throw new IllegalArgumentException("距离覆盖太窄");
            double[][] normal = new double[3][3]; double[] rhsV = new double[3], rhsB = new double[3];
            for (Sample s : samples) {
                double u = (s.distance - m.center) / m.scale;
                double[] basis = {1, u, u*u};
                for (int i = 0; i < 3; i++) {
                    rhsV[i] += basis[i] * s.velocity; rhsB[i] += basis[i] * s.board;
                    for (int j = 0; j < 3; j++) normal[i][j] += basis[i] * basis[j];
                }
            }
            m.velocity = solve(normal, rhsV); m.board = solve(normal, rhsB);
            for (Sample s : samples) {
                double u = (s.distance - m.center) / m.scale;
                m.rmsVelocity += Math.pow(value(m.velocity, u) - s.velocity, 2);
                m.rmsBoard += Math.pow(value(m.board, u) - s.board, 2);
            }
            m.rmsVelocity = Math.sqrt(m.rmsVelocity / samples.size()); m.rmsBoard = Math.sqrt(m.rmsBoard / samples.size());
            return m;
        }
        static double value(double[] c, double u) { return c[0] + c[1]*u + c[2]*u*u; }
        private static double[] solve(double[][] matrix, double[] rhs) {
            double[][] a = new double[3][4];
            for (int i = 0; i < 3; i++) { System.arraycopy(matrix[i], 0, a[i], 0, 3); a[i][3] = rhs[i]; }
            for (int i = 0; i < 3; i++) {
                int pivot = i;
                for (int j = i+1; j < 3; j++) if (Math.abs(a[j][i]) > Math.abs(a[pivot][i])) pivot = j;
                double[] swap = a[i]; a[i] = a[pivot]; a[pivot] = swap;
                if (Math.abs(a[i][i]) < 1e-10) throw new IllegalArgumentException("距离点重复，无法拟合");
                double divisor = a[i][i];
                for (int j = i; j < 4; j++) a[i][j] /= divisor;
                for (int j = 0; j < 3; j++) if (j != i) {
                    double factor = a[j][i]; for (int k = i; k < 4; k++) a[j][k] -= factor * a[i][k];
                }
            }
            return new double[]{a[0][3], a[1][3], a[2][3]};
        }
    }
}
