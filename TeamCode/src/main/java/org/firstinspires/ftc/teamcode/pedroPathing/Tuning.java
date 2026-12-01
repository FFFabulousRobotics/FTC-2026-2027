package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.PinpointLocalization;

/** 3.x 基础验证入口。2.x Panels 菜单源码已备份，不能调用已删除的控制器 API。 */
@Configurable
@TeleOp(name = "Tuning", group = "Pedro Pathing")
public class Tuning extends OpMode {
    public static double DISTANCE_IN = 24;
    public static double MAX_POWER = 0.35;
    public static double TIMEOUT_S = 15;
    private enum Test { LOCALIZATION, MANUAL, LINE, STRAFE, HEADING, TRIANGLE, CIRCLE }
    private Test selected = Test.LOCALIZATION;
    private final PinpointLocalization localization = new PinpointLocalization();
    private final ElapsedTime timer = new ElapsedTime();
    private Constants.ControllerSettings settings;
    private Follower follower;
    private boolean active;
    private String status = "保持静止，等待 Pinpoint READY";

    @Override public void init() {
        settings = Constants.controllerSettings.copy();
        settings.maxPower = MAX_POWER;
        follower = Constants.createFollower(hardwareMap, settings);
        localization.initAuto(hardwareMap, Pose.zero());
        telemetry.setMsTransmissionInterval(100);
    }
    @Override public void init_loop() { localization.update(); show(); }
    @Override public void start() {
        if (localization.isReady()) follower.setPose(Pose.zero());
    }
    @Override public void loop() {
        localization.update();
        settings.maxPower = Math.max(0, Math.min(1, MAX_POWER));
        if (gamepad1.b) {
            follower.stop(); active = false; status = "B 已停止";
            show(); return;
        }
        if (!active && (gamepad1.dpadRightWasPressed() || gamepad1.dpadLeftWasPressed())) {
            int direction = gamepad1.dpad_right ? 1 : -1;
            selected = Test.values()[(selected.ordinal() + direction + Test.values().length) % Test.values().length];
            follower.stop();
        }
        if (!localization.isReady()) { follower.stop(); show(); return; }
        if (!active && gamepad1.xWasPressed()) {
            follower.setPose(Pose.zero());
            status = "已将当前位置设为测试原点";
        }
        if (selected == Test.MANUAL) {
            if (gamepad1.right_trigger > 0.2) {
                follower.manual(deadband(-gamepad1.left_stick_y), deadband(-gamepad1.left_stick_x),
                        deadband(-gamepad1.right_stick_x));
            } else follower.stop();
        } else if (!active && gamepad1.aWasPressed()) {
            Pose origin = follower.pose();
            if (selected == Test.HEADING) follower.hold(origin.withHeading(origin.heading() + Math.PI / 2), false);
            else if (selected != Test.LOCALIZATION) {
                follower.holdEnd.set(false);
                follower.follow(route(origin));
            }
            active = selected != Test.LOCALIZATION;
            timer.reset(); status = "运行 " + selected;
        }
        follower.update();
        if (active && ((selected != Test.HEADING && !follower.isBusy()) || timer.seconds() > TIMEOUT_S)) {
            boolean timeout = timer.seconds() > TIMEOUT_S;
            follower.stop(); active = false;
            status = timeout ? "已到时限，停止；不代表到达" : "路径结束；检查实际误差";
        }
        show();
    }
    private Path route(Pose o) {
        double d = Math.max(2, Math.min(48, DISTANCE_IN));
        if (selected == Test.STRAFE) return Paths.line(o, local(o, 0, d)).constant(o);
        if (selected == Test.TRIANGLE) {
            Pose a = local(o, d, 0), b = local(o, d, d);
            return Paths.path(Paths.line(o, a), Paths.line(a, b), Paths.line(b, o)).constant(o);
        }
        if (selected == Test.CIRCLE) {
            double r = d / 2, k = 0.5522847498 * r;
            Pose top = local(o, r, r), right = local(o, 2*r, 0), bottom = local(o, r, -r);
            return Paths.path(
                    Paths.curve(o, local(o, 0, k), local(o, r-k, r), top),
                    Paths.curve(top, local(o, r+k, r), local(o, 2*r, k), right),
                    Paths.curve(right, local(o, 2*r, -k), local(o, r+k, -r), bottom),
                    Paths.curve(bottom, local(o, r-k, -r), local(o, 0, -k), o)).constant(o);
        }
        return Paths.line(o, local(o, d, 0)).constant(o);
    }
    private static Pose local(Pose origin, double forward, double left) {
        return origin.compose(new Pose(forward, left, 0));
    }
    private static double deadband(double x) { return Math.abs(x) < 0.05 ? 0 : x; }
    private void show() {
        telemetry.addData("Pedro", "3.0.2 / Foresight，迁移初值待上机验收");
        telemetry.addData("项目", selected);
        telemetry.addLine("左右键选项目；A 运行；B 停止；X（空闲时）设当前测试原点");
        telemetry.addLine("MANUAL：按住 R2，左摇杆移动，右摇杆转向；无头关闭");
        telemetry.addLine("HEADING 为保持 +90°，B 停止或到时限停止");
        telemetry.addLine("独立 Heading / Translational PIDF Auto Tuner 和 Pinpoint Test 仍可使用");
        telemetry.addData("Pinpoint", localization.getDriver().getDeviceStatus());
        telemetry.addData("状态", status);
        Pose pose = follower.pose();
        telemetry.addData("Pose (in, deg)", "%.2f / %.2f / %.2f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("功率上限", settings.maxPower);
        telemetry.addData("路径状态", "%s | busy %s", follower.mode(), follower.isBusy());
        telemetry.update();
    }
    @Override public void stop() { if (follower != null) follower.stop(); }
}
