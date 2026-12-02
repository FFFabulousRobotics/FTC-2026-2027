package org.firstinspires.ftc.teamcode.Test;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.PinpointLocalization;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Visualizer 五段路线测试；仅控制底盘。距离 inch，PoseFactory 输入角度为 degree。 */
@Autonomous(name = "AutoTest", group = "Test")
public class AutoTest extends LinearOpMode {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(57.6755, 8.0134, 0);
    private final Pose control1 = poses.of(4.0692, 66.2311, 0);
    private final Pose point1 = poses.of(46.1826, 134.541, 90);
    private final Pose point2 = poses.of(59.1924, 128.0435, -90);
    private final Pose control3 = poses.of(13.9352, 82.9398, 0);
    private final Pose point3 = poses.of(14.3841, 45.6491, -180);
    private final Pose point4 = poses.of(57.1435, 8.1146, 90);
    private final Pose point5 = poses.of(9.8117, 102.3094, 116.679);

    private final PinpointLocalization localization = new PinpointLocalization();
    private Follower follower;

    private Command autoRoutine() {
        return sequential(
                // 首段从起点 0° 逐渐转到 90°，避免一启动就要求保持 90°。
                follow(follower, Paths.curve(start, control1, point1).linear(start, point1)),
                follow(follower, Paths.line(point1, point2).linear(point1, point2)),
                follow(follower, Paths.curve(point2, control3, point3).linear(point2, point3)),
                follow(follower, Paths.line(point3, point4).linear(point3, point4)),
                follow(follower, Paths.line(point4, point5).tangent())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        try {
            Constants.ControllerSettings settings = Constants.controllerSettings.copy();
            settings.maxPower = 0.3;
            follower = Constants.createFollower(hardwareMap, settings);
            localization.initAuto(hardwareMap, start);

            while (!isStarted() && !isStopRequested()) {
                localization.update();
                follower.update();
                telemetry.addLine("AutoTest：五段路线；底盘功率上限 0.30");
                telemetry.addLine("按 Visualizer 坐标系摆放：起点 (57.6755, 8.0134)，车头 0°");
                telemetry.addLine("初始化时保持静止，Pinpoint ready 后再按 START");
                telemetry.addData("Pinpoint ready", localization.isReady());
                addPoseTelemetry();
                telemetry.update();
                sleep(20);
            }

            if (isStopRequested()) return;
            localization.update();
            if (!localization.isReady()) {
                telemetry.addLine("Pinpoint 尚未就绪，路线未启动；请重新 INIT 并等待 ready");
                telemetry.update();
                return;
            }

            follower.setPose(start);
            follower.update();
            Scheduler.schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                addPoseTelemetry();
                telemetry.addData("Following", follower.isBusy());
                if (follower.currentPath() != null) {
                    telemetry.addData("Distance remaining (in)", follower.distanceToEndpoint());
                }
                telemetry.update();
                idle();
            }
        } finally {
            Scheduler.reset();
            if (follower != null) {
                follower.stop();
                // Pedro 3 的 stop 切到 IDLE；update 才实际向底盘下发停止。
                follower.update();
            }
        }
    }

    private void addPoseTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x (in)", "%.2f", pose.x());
        telemetry.addData("y (in)", "%.2f", pose.y());
        telemetry.addData("heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
    }
}
