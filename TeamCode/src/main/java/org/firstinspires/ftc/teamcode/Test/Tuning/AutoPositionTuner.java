package org.firstinspires.ftc.teamcode.Test.Tuning;

import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Auto.Position;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.Pinpoint;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/** 手动测量 NewBee 途经点。切换目标只改变对照坐标，不移动底盘或重置 PP。 */
@TeleOp(name = "Auto Position Tuner", group = "Tuning")
public class AutoPositionTuner extends OpMode {
    private enum Point {
        START1_SHOOT1(Position.START_POSE_1),
        FLOWER_1_PRED(Position.FLOWER_1_PRED),
        FLOWER_1_INTAKING(Position.FLOWER_1_INTAKING),
        HIVE_EXIT(Position.HIVE_EXIT),
        SHOOT_2(Position.SHOOT_2),
        FLOWER_2_PRED(Position.FLOWER_2_PRED),
        FLOWER_2_INTAKING(Position.FLOWER_2_INTAKING),
        PARK(Position.PARK),
        GARDEN_PRED(Position.GARDEN_PRED),
        GARDEN_INTAKING(Position.GARDEN_INTAKING),
        SHOOT_1_PRE(Position.SHOOT_1_PRE);

        final Pose target;

        Point(Pose target) {
            this.target = target;
        }
    }

    private final Drive drive = new Drive();
    private final Pinpoint pinpoint = new Pinpoint();
    private final Point[] points = Point.values();
    private final Pose[] saved = new Pose[points.length];
    private int index;
    private boolean initialized;
    private File log;
    private String status;

    @Override
    public void init() {
        drive.init(hardwareMap);
        pinpoint.init(hardwareMap);
        Pinpoint.pp.resetPosAndIMU();
        initialized = false;
        index = 0;
        java.util.Arrays.fill(saved, null);
        log = new File(AppUtil.FIRST_FOLDER, "newbee_positions_" + System.currentTimeMillis() + ".csv");
        status = "A 记录当前实测位姿";
        telemetry.setMsTransmissionInterval(100);
    }

    private boolean updatePose() {
        pinpoint.update();
        if (Pinpoint.pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        if (!initialized) {
            pinpoint.setPose(Position.START_POSE_1);
            initialized = true;
            pinpoint.update();
        }
        return true;
    }

    @Override
    public void init_loop() {
        telemetry.addLine(updatePose() ? "START1 已设置" : "在 START1 保持静止，等待校准");
        telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
        telemetry.addLine("左杆平移，右杆转向，按住 LB 慢速");
        telemetry.addLine("十字键左右选点，A 记录，X 重置 START1，RB 左上角校准");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (!updatePose()) {
            drive.stop();
            telemetry.addData("Pinpoint", Pinpoint.pp.getDeviceStatus());
            telemetry.update();
            return;
        }

        if (gamepad1.xWasPressed()) {
            pinpoint.setPose(Position.START_POSE_1);
            pinpoint.update();
        } else if (gamepad1.rightBumperWasPressed()) {
            pinpoint.setPose(Position.MANUAL_RESET);
            pinpoint.update();
        }
        drive.update(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                gamepad1.left_bumper ? 0.35 : 0.65);

        int step = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        index = (index + step + points.length) % points.length;
        Point point = points[index];
        Pose target = point.target;
        Pose actual = new Pose(Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH),
                Pinpoint.pp.getHeading(AngleUnit.RADIANS));
        if (gamepad1.aWasPressed()) record(point, actual);

        telemetry.addData("选点 ← →", "%d/%d  %s", index + 1, points.length, point);
        telemetry.addData("目标 X/Y/角度", format(target));
        telemetry.addData("实测 X/Y/角度", format(actual));
        telemetry.addData("实测 − 目标", "%+.2f / %+.2f in / %+.1f°",
                actual.getX() - target.getX(), actual.getY() - target.getY(),
                AngleUnit.normalizeDegrees(Math.toDegrees(actual.getHeading() - target.getHeading())));
        telemetry.addData("本点上次记录", saved[index] == null ? "未记录" : format(saved[index]));
        telemetry.addLine(status);
        telemetry.addLine("LB 慢速 · A 记录 · X 重置 START1 · RB 左上角校准");
        telemetry.update();
    }

    private static String format(Pose pose) {
        return String.format(Locale.US, "%.2f / %.2f in / %.1f°",
                pose.getX(), pose.getY(), AngleUnit.normalizeDegrees(Math.toDegrees(pose.getHeading())));
    }

    private void record(Point point, Pose actual) {
        saved[index] = actual;
        try (FileWriter writer = new FileWriter(log, true)) {
            if (log.length() == 0) writer.write("point,x_in,y_in,heading_deg,target_x_in,target_y_in,target_heading_deg\n");
            writer.write(String.format(Locale.US, "%s,%.4f,%.4f,%.3f,%.4f,%.4f,%.3f%n",
                    point, actual.getX(), actual.getY(), AngleUnit.normalizeDegrees(Math.toDegrees(actual.getHeading())),
                    point.target.getX(), point.target.getY(), AngleUnit.normalizeDegrees(Math.toDegrees(point.target.getHeading()))));
            status = "已记录 " + point + " · " + log.getName();
        } catch (IOException e) {
            status = "仅本次保留，CSV 写入失败 " + e.getMessage();
        }
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
