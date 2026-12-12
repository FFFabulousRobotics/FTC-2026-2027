package org.firstinspires.ftc.teamcode;

import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Pinpoint 配置和刷新入口；初始化不重置当前场地坐标。 */
public class Pinpoint {
    public static GoBildaPinpointDriver pp;
    // 本机 PP 参数只在这里配置；Pedro 和直接读取 PP 的模块共用。
    public static final PinpointConstants config = new PinpointConstants()
            .hardwareMapName("pp")
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(0.0)
            .strafePodX(-86.0 / 25.4)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

    public void init(HardwareMap hardwareMap) {
        pp = hardwareMap.get(GoBildaPinpointDriver.class, config.hardwareMapName);
        pp.setOffsets(config.forwardPodY, config.strafePodX, config.distanceUnit);
        pp.setEncoderDirections(config.forwardEncoderDirection, config.strafeEncoderDirection);
        pp.setEncoderResolution(config.encoderResolution);
    }

    public void setPose(Pose pose) {
        pp.setPosition(new Pose2D(DistanceUnit.INCH, pose.getX(), pose.getY(),
                AngleUnit.RADIANS, pose.getHeading()));
    }

    /** 由循环持续调用，每次读取一次最新定位数据。 */
    public void update() {
        pp.update();
    }
}
