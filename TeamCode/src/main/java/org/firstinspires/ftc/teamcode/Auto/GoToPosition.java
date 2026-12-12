package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.MathFunctions;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathBuilder;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class GoToPosition {
    private Follower follower;
    private PathBuilder path;
    private Pose target;
    private boolean poseSet, driving;

    public void init(HardwareMap hardwareMap) {
        follower = Constants.createFollower(hardwareMap);
        // Pedro 刷新一次定位，Shoot、Board、Turret 共用同一份 PP 数据。
        Pinpoint.pp = ((PinpointLocalizer) follower.getPoseTracker().getLocalizer()).getPinpoint();
        Pinpoint.pp.resetPosAndIMU();
        poseSet = driving = false;
    }

    public boolean prepare(Pose start) {
        follower.updatePose();
        if (Pinpoint.pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        if (!poseSet) {
            follower.setStartingPose(start);
            poseSet = true;
            return false;
        }
        return near(start);
    }

    public boolean update() {
        if (driving) follower.update();
        else follower.updatePose();
        Pose pose = getPose();
        return Pinpoint.pp.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
                && Double.isFinite(pose.getHeading());
    }

    public Pose getPose() {
        return follower.getPose();
    }

    public GoToPosition from(Pose start) {
        path = follower.pathBuilder();
        target = start;
        return this;
    }

    public GoToPosition lineTo(Pose end) {
        path.addPath(new BezierLine(target, end))
                .setLinearHeadingInterpolation(target.getHeading(), end.getHeading());
        target = end;
        return this;
    }

    // 依次传入控制点和终点，保留 Visualizer 的整段曲线。
    public GoToPosition curveTo(Pose... points) {
        if (points.length < 2) throw new IllegalArgumentException("曲线至少需要一个控制点和一个终点");
        Pose end = points[points.length - 1];
        Pose[] curve = new Pose[points.length + 1];
        curve[0] = target;
        System.arraycopy(points, 0, curve, 1, points.length);
        double startHeading = MathFunctions.normalizeAngle(target.getHeading());
        double endHeading = MathFunctions.normalizeAngle(end.getHeading());
        // 180° 掉头沿同一侧往返，270° → 90° 经 180°，回程反过来。
        path.addPath(new BezierCurve(curve));
        if (Math.abs(startHeading - endHeading - Math.PI) < 1e-6) {
            path.setHeadingInterpolation(HeadingInterpolator.reversedLinear(startHeading, endHeading));
        } else {
            path.setLinearHeadingInterpolation(startHeading, endHeading);
        }
        target = end;
        return this;
    }

    public void follow(double power) {
        follower.followPath(path.build(), power, true);
        driving = true;
    }

    public boolean near(Pose end) {
        return near(end, 1.0);
    }

    public boolean near(Pose end, double toleranceIn) {
        Pose pose = getPose();
        return pose.distanceFrom(end) <= toleranceIn && Double.isFinite(pose.getHeading())
                && MathFunctions.getSmallestAngleDifference(pose.getHeading(), end.getHeading()) <= Math.toRadians(5);
    }

    public boolean arrived() {
        return !follower.isBusy() && near(target);
    }

    public void stop() {
        driving = false;
        if (follower != null) follower.breakFollowing();
    }
}
