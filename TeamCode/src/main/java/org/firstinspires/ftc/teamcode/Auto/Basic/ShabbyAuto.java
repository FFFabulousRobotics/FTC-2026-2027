package org.firstinspires.ftc.teamcode.Auto.Basic;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;

/** START2 到 PARK2，车头朝右，沿左墙向车身右侧平移。 */
@Configurable
@Autonomous(name = "ShabbyAuto", group = "Auto")
public class ShabbyAuto extends OpMode {
    public static double MAX_POWER = 0.25;
    public static double MOVE_TIMEOUT_S = 4.0;
    public static double READY_TIMEOUT_S = 3.0;

    private enum State { WAITING, MOVING, DONE, FAILED }
    private final Drive drive = new Drive();
    private final Pinpoint pinpoint = new Pinpoint();
    private final ElapsedTime timer = new ElapsedTime();
    private final Pose park = Position.PARK_2;
    private State state = State.WAITING;
    private boolean poseApplied;
    private String status = "等待定位";

    @Override
    public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        Pinpoint.pp.resetPosAndIMU();
        poseApplied = false;
    }

    private boolean updatePose() {
        pinpoint.update();
        if (Pinpoint.pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        if (!poseApplied) {
            pinpoint.setPose(Position.START_POSE_2);
            poseApplied = true;
            return false;
        }
        return true;
    }

    @Override
    public void init_loop() {
        boolean ready = updatePose();
        telemetry.addLine("START2 车尾贴左墙，右侧对齐装载区上沿，车头朝右");
        telemetry.addData("Pinpoint", ready ? "就绪" : "等待定位");
        telemetry.addData("Y (in)", "%.2f → %.2f", Position.START_POSE_2.getY(), park.getY());
        telemetry.update();
    }

    @Override
    public void start() {
        state = State.WAITING;
        status = "等待定位";
        timer.reset();
    }

    @Override
    public void loop() {
        boolean ready = updatePose();
        double x = Pinpoint.pp.getPosX(DistanceUnit.INCH);
        double y = Pinpoint.pp.getPosY(DistanceUnit.INCH);
        double heading = Pinpoint.pp.getHeading(AngleUnit.DEGREES);
        boolean valid = ready && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);

        if (state == State.WAITING) {
            if (valid && Math.abs(y - Position.START_POSE_2.getY()) < 1.0) {
                state = State.MOVING;
                status = "右移至 PARK2";
                timer.reset();
            } else if (timer.seconds() >= READY_TIMEOUT_S) {
                finish(State.FAILED, "起点定位超时");
            }
        }

        if (state == State.MOVING) {
            double remaining = y - park.getY();
            if (!valid) {
                finish(State.FAILED, "定位异常");
            } else if (remaining <= 0.25) {
                if (remaining < -2 || Math.abs(x - park.getX()) > 2 || Math.abs(heading) > 5) {
                    finish(State.FAILED, "停车偏差较大，请确认压线");
                } else {
                    finish(State.DONE, "已到 PARK2");
                }
            } else if (timer.seconds() >= MOVE_TIMEOUT_S) {
                finish(State.FAILED, "右移超时");
            } else {
                // 朝向 0° 时，车身右移使场地 Y 减小。
                double power = Math.min(Range.clip(MAX_POWER, 0, 1), 0.12 + 0.035 * remaining);
                // 只在车尾离墙超过半英寸时修正，避免持续顶墙。
                double forward = Range.clip((park.getX() + 0.5 - x) * 0.2, -0.3, 0);
                double turn = Range.clip(heading * 0.05, -0.3, 0.3);
                drive.update(forward, 1, turn, power);
            }
        }

        telemetry.addData("State", status);
        telemetry.addData("Y / PARK2 (in)", "%.2f / %.2f", y, park.getY());
        telemetry.addData("X / Heading", "%.2f / %.1f°", x, heading);
        telemetry.update();
    }

    private void finish(State result, String message) {
        drive.stop();
        state = result;
        status = message;
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
