package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Pedro 3.0.2。距离 inch、朝向 rad；实测定位参数与 2.x PID 数值保留。
 * Foresight 与 2.x 控制算法不同，保留的 PID 仅作为迁移初值，须上机重新验收。
 * 速度和自然减速度沿用 2.1.2 原库默认值，并非本机实测结果。
 * 新增制动位移模型由这些默认减速度按 v²/(2a) 估算，亦需重新标定。
 */
@Configurable
public class Constants {
    public static double MAX_FORWARD_VELOCITY = 81.34056;
    public static double MAX_STRAFE_VELOCITY = 65.43028;
    public static double NATURAL_FORWARD_DECELERATION = 34.62719;
    public static double NATURAL_STRAFE_DECELERATION = 78.15554;
    // NaN 表示保留设备当前 yaw scalar；只有独立实测后才填写正数。
    public static double PINPOINT_YAW_SCALAR = Double.NaN;

    public static class Gains {
        public double P, I, D, F;
        public Gains(double p, double i, double d, double f) { setCoefficients(p, i, d, f); }
        public void setCoefficients(double p, double i, double d, double f) {
            P = p; I = i; D = d; F = f;
        }
        public Gains copy() { return new Gains(P, I, D, F); }
    }

    /** 本地调参器的独立参数对象，不冒充被移除的 FollowerConstants。 */
    public static class ControllerSettings {
        public Gains coefficientsHeadingPIDF = new Gains(3.38097802, 0, 0.17034056, 0.01);
        public Gains coefficientsTranslationalPIDF = new Gains(0.25714286, 0, 0.01966863, 0);
        public double maxPower = 1.0;
        public ControllerSettings copy() {
            ControllerSettings result = new ControllerSettings();
            result.coefficientsHeadingPIDF = coefficientsHeadingPIDF.copy();
            result.coefficientsTranslationalPIDF = coefficientsTranslationalPIDF.copy();
            result.maxPower = maxPower;
            return result;
        }
    }
    public static ControllerSettings controllerSettings = new ControllerSettings();

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf"); c.backLeftName.set("lb");
        c.frontRightName.set("rf"); c.backRightName.set("rb");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pp");
        c.xPodOffset.set(0.070778);
        c.yPodOffset.set(-1.264770);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // 坐标/IMU 初始化仍由 PinpointLocalization.initAuto 显式管理，构建 follower 不重置。
        c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
    });

    /** 给每个 follower 独立的控制器历史；数值可通过共享 Gains 调整。 */
    public static ForesightConfig createForesightConfig(ControllerSettings settings) {
        return new ForesightConfig(c -> {
            c.headingFeedback.set(controller(settings.coefficientsHeadingPIDF));
            c.forwardTranslational.set(controller(settings.coefficientsTranslationalPIDF));
            c.strafeTranslational.set(controller(settings.coefficientsTranslationalPIDF));
            c.coast.set(Controller.proportionalFeedforward(1.0 / MAX_FORWARD_VELOCITY));
            c.brake.set(Controller.proportionalFeedforward(1.0 / MAX_FORWARD_VELOCITY));
            c.linearBrakeCoefficients.set(Matrix.diag(0, 0));
            c.quadraticBrakeCoefficients.set(Matrix.diag(
                    1.0 / (2 * NATURAL_FORWARD_DECELERATION),
                    1.0 / (2 * NATURAL_STRAFE_DECELERATION)));
            // 尚无角向制动辨识值，由已保留的 heading PD 负责修正。
            c.headingBrakeCoefficients.set(Vector2D.zero());
            c.maxAchievableForwardVelocity.set(MAX_FORWARD_VELOCITY);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
            c.naturalForwardDeceleration.set(NATURAL_FORWARD_DECELERATION);
            c.naturalStrafeDeceleration.set(NATURAL_STRAFE_DECELERATION);
        });
    }

    private static Controller controller(Gains gains) {
        return new Controller() {
            private final PIDController pid = Controller.pid(gains.P, gains.I, gains.D);
            @Override public double calculate(double target, double error) {
                pid.kP = gains.P; pid.kI = gains.I; pid.kD = gains.D;
                return pid.calculate(target, error) + gains.F * Math.signum(error);
            }
            @Override public double calculate(double target, double error, double velocity) {
                pid.kP = gains.P; pid.kI = gains.I; pid.kD = gains.D;
                return pid.calculate(target, error, velocity) + gains.F * Math.signum(error);
            }
            @Override public void reset() { pid.reset(); }
        };
    }

    /** 与 Visualizer 的 Constants.create(hardwareMap) 写法一致。 */
    public static Follower create(HardwareMap hardwareMap) {
        return createFollower(hardwareMap);
    }
    public static Follower createFollower(HardwareMap hardwareMap) {
        return createFollower(hardwareMap, controllerSettings);
    }
    public static Follower createFollower(HardwareMap hardwareMap, ControllerSettings settings) {
        applyPinpointYawScalar(hardwareMap);
        return new Follower(new PinpointLocalizer(hardwareMap, localizerConfig),
                new LimitedMecanum(hardwareMap, settings),
                new Foresight(createForesightConfig(settings)));
    }

    public static void applyPinpointYawScalar(HardwareMap hardwareMap) {
        if (Double.isFinite(PINPOINT_YAW_SCALAR) && PINPOINT_YAW_SCALAR > 0) {
            hardwareMap.get(GoBildaPinpointDriver.class, localizerConfig.name.get())
                    .setYawScalar(PINPOINT_YAW_SCALAR);
        }
    }

    private static final class LimitedMecanum extends Mecanum {
        private final ControllerSettings settings;
        LimitedMecanum(HardwareMap hardwareMap, ControllerSettings settings) {
            super(hardwareMap, drivetrainConfig);
            this.settings = settings;
        }
        @Override public void drive(DrivePowers powers, boolean manual) {
            double limit = Math.max(0, Math.min(1, settings.maxPower));
            double f = powers.forward(), s = powers.strafe(), t = powers.turn();
            double maximum = Math.max(Math.max(Math.abs(f-s-t), Math.abs(f+s+t)),
                    Math.max(Math.abs(f+s-t), Math.abs(f-s+t)));
            // 上限是裁剪阈值，不是所有输入的额外倍率；继电辨识的小功率必须保持原幅值。
            double scale = maximum > limit ? (maximum > 0 ? limit / maximum : 0) : 1;
            super.drive(new DrivePowers(f * scale, s * scale, t * scale), manual);
        }
    }
}
