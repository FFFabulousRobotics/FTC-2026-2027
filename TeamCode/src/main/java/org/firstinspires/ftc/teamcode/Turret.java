package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Auto.Position;

@Configurable
public class Turret {
    // 去年云台的初始参数；今年需实测传动比、舵机行程、零位、预紧和轴心偏移。
    public static double TURRET_GEAR_RATIO = 0.89;
    public static double TURRET_SERVO_RANGE_DEG = 353;
    public static double TURRET_SERVO_OFFSET = 0.0;
    /** Paired-servo preload: added to t1 and subtracted from t2. */
    public static double TURRET_SERVO_INTERLOCK_OFFSET = 0.0035;
    /** Robot-center to turret-center distance; positive means behind the robot. */
    public static double TURRET_REAR_OFFSET_IN = 1.77;
    public static double TURRET_ANGLE_SIGN = 1.0;
    public static double TURRET_MIN_SAFE_ANGLE = -180.0;
    public static double TURRET_MAX_SAFE_ANGLE = 180.0;

    // Aiming behavior.
    public static double OMEGA_FEEDFORWARD_GAIN = 1.0;
    /** Friend-code angular-velocity compensation time. */
    public static double SERVO_RESPONSE_LATENCY = 0.1;
    public static double OMEGA_FILTER_ALPHA = 0.7;
    /** Smoothing time constant (s); ~0.04 = smooth but quick at 50 Hz. */
    public static double SERVO_FILTER_TAU_S = 0.04;
    /** Prevents a wrap crossing from commanding almost the full servo travel at once. */
    public static double TURRET_MAX_SLEW_RATE_DEG_PER_SEC = 540.0;
    /** Hold the nearest endpoint for small unreachable crossings past +/-180 degrees. */
    public static double TURRET_WRAP_HOLD_HYSTERESIS_DEG = 15.0;
    /** Caps the time used by the slew limiter after a delayed robot loop. */
    public static double TURRET_CONTROL_MAX_DT_S = 0.05;

    // One servo pulse step (1 us over the 500-2500 us range).
    private static final double SERVO_POSITION_QUANTUM = 1.0 / 2000.0;

    /** What the aim loop produced this iteration — feed telemetry with it. */
    public static class AimResult {
        public boolean hasTarget;
        public double distance;
        public double targetTurretAngleDeg;
        public double turretAngleDeg;
        public double aimErrorDeg;
        public boolean wrapProtected;
    }

    private ServoImplEx leftturret, rightturret;
    private GoBildaPinpointDriver pp;
    private double yawOffsetDeg;
    private double filteredOmega;
    private boolean omegaFilterInitialized;
    private double filteredTargetAngle;
    private long lastUpdateNanos;
    private double lastServoPosition = 0.5;
    private double lastServo1Position = 0.5;
    private double lastServo2Position = 0.5;
    private double lastWrittenServo1Position = Double.NaN;
    private double lastWrittenServo2Position = Double.NaN;

    public void init(HardwareMap hardwareMap) {
        yawOffsetDeg = 0;
        omegaFilterInitialized = false;
        leftturret = hardwareMap.get(ServoImplEx.class, "leftturret");
        rightturret = hardwareMap.get(ServoImplEx.class, "rightturret");
        PwmControl.PwmRange range = new PwmControl.PwmRange(500, 2500);
        leftturret.setPwmRange(range);
        rightturret.setPwmRange(range);
        leftturret.setDirection(Servo.Direction.FORWARD);
        rightturret.setDirection(Servo.Direction.FORWARD);
        lastWrittenServo1Position = lastWrittenServo2Position = Double.NaN;
        pp = hardwareMap.get(GoBildaPinpointDriver.class, "pp");
        // 沿用 SDK 最近的双舵机命令；不初始化、归零或刷新 PP。
        double previousBase = (leftturret.getPosition() + rightturret.getPosition()) * 0.5;
        double previousAngle = (previousBase - 0.5 - TURRET_SERVO_OFFSET)
                * TURRET_SERVO_RANGE_DEG / (TURRET_ANGLE_SIGN * TURRET_GEAR_RATIO);
        if (isAngleSafe(previousAngle)) {
            filteredTargetAngle = previousAngle;
            lastUpdateNanos = System.nanoTime();
            commandTurretAngle(filteredTargetAngle);
        } else center();
        leftturret.setPwmEnable();
        rightturret.setPwmEnable();
    }

    /** 主循环先刷新 PP；自动按所在半场选目标。 */
    public AimResult update() {
        return update(null);
    }

    public void feedforward(boolean addsub) {
        yawOffsetDeg = normalizeDeg(yawOffsetDeg + (addsub ? 1 : -1));
    }

    public void resetFeed() {
        yawOffsetDeg = 0;
    }

    public double getFeed() {
        return yawOffsetDeg;
    }

    /** 自动需要指定目标时，仅传入目标坐标。 */
    public AimResult update(Pose goal) {
        AimResult result = new AimResult();
        result.turretAngleDeg = filteredTargetAngle;
        if (pp.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            omegaFilterInitialized = false;
            lastUpdateNanos = System.nanoTime();
            return result;
        }
        double x = pp.getPosX(DistanceUnit.INCH), y = pp.getPosY(DistanceUnit.INCH);
        if (goal == null) goal = x > Position.MIDDLE ? Position.SHOOT_POSE_2 : Position.SHOOT_POSE_1;
        return calculateAim(x, y, pp.getHeading(AngleUnit.DEGREES),
                pp.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES),
                goal.getX(), goal.getY());
    }

    private AimResult calculateAim(double robotX, double robotY, double headingDeg,
                            double omegaDegPerSec, double targetX, double targetY) {
        AimResult result = new AimResult();
        double dt = calculateDtSeconds();
        double controlDt = dt > 0
                ? Math.min(dt, Math.max(0.001, TURRET_CONTROL_MAX_DT_S))
                : 0.02;

        // Pinpoint reports the robot center. Rotate the rearward robot-frame
        // offset into field coordinates to aim from the actual turret pivot.
        double turretX = turretX(robotX, headingDeg);
        double turretY = turretY(robotY, headingDeg);

        double targetVectorX = targetX - turretX;
        double targetVectorY = targetY - turretY;
        result.distance = Math.hypot(targetVectorX, targetVectorY);
        if (!Double.isFinite(result.distance) || result.distance < 0.1
                || !Double.isFinite(headingDeg) || !Double.isFinite(omegaDegPerSec)) {
            center();
            return result;
        }

        if (!omegaFilterInitialized) {
            filteredOmega = omegaDegPerSec;
            omegaFilterInitialized = true;
        } else {
            filteredOmega += OMEGA_FILTER_ALPHA * (omegaDegPerSec - filteredOmega);
        }

        double absoluteYaw = Math.toDegrees(
                Math.atan2(targetVectorY, targetVectorX));
        double relativeAngle = normalizeDeg(
                absoluteYaw - normalizeDeg(headingDeg) + yawOffsetDeg);
        // Lead the servo by the robot's rotation over its response latency.
        double feedforward = -OMEGA_FEEDFORWARD_GAIN * filteredOmega * SERVO_RESPONSE_LATENCY;
        double targetAngle = normalizeDeg(relativeAngle + feedforward);
        result.targetTurretAngleDeg = targetAngle;

        if (!isAngleSafe(targetAngle)) {
            center();
            return result;
        }

        double nearestEquivalent = filteredTargetAngle
                + normalizeDeg(targetAngle - filteredTargetAngle);
        result.wrapProtected = nearestEquivalent < TURRET_MIN_SAFE_ANGLE
                || nearestEquivalent > TURRET_MAX_SAFE_ANGLE;
        double servoReachableTarget = chooseServoReachableTarget(
                targetAngle, nearestEquivalent);

        double alpha = SERVO_FILTER_TAU_S > 0
                ? 1.0 - Math.exp(-controlDt / SERVO_FILTER_TAU_S) : 1.0;
        double filteredStep = (servoReachableTarget - filteredTargetAngle) * alpha;
        double maxStep = Math.max(0.0, TURRET_MAX_SLEW_RATE_DEG_PER_SEC) * controlDt;
        filteredTargetAngle = Range.clip(
                filteredTargetAngle + Range.clip(filteredStep, -maxStep, maxStep),
                TURRET_MIN_SAFE_ANGLE, TURRET_MAX_SAFE_ANGLE);

        result.hasTarget = true;
        result.turretAngleDeg = filteredTargetAngle;
        result.aimErrorDeg = normalizeDeg(targetAngle - filteredTargetAngle);
        commandTurretAngle(filteredTargetAngle);
        return result;
    }

    private void center() {
        filteredTargetAngle = 0;
        lastUpdateNanos = System.nanoTime();
        commandTurretAngle(0);
    }

    public double getLastServoPosition() {
        return lastServoPosition;
    }

    public double getLastServo1Position() {
        return lastServo1Position;
    }

    public double getLastServo2Position() {
        return lastServo2Position;
    }

    private void commandTurretAngle(double angleDeg) {
        double basePosition = 0.5
                + TURRET_ANGLE_SIGN * angleDeg * TURRET_GEAR_RATIO / TURRET_SERVO_RANGE_DEG
                + TURRET_SERVO_OFFSET;
        lastServoPosition = quantize(Range.clip(basePosition, 0.0, 1.0));
        lastServo1Position = quantize(Range.clip(
                basePosition + TURRET_SERVO_INTERLOCK_OFFSET, 0.0, 1.0));
        lastServo2Position = quantize(Range.clip(
                basePosition - TURRET_SERVO_INTERLOCK_OFFSET, 0.0, 1.0));

        if (lastServo1Position != lastWrittenServo1Position) {
            leftturret.setPosition(lastServo1Position);
            lastWrittenServo1Position = lastServo1Position;
        }
        if (lastServo2Position != lastWrittenServo2Position) {
            rightturret.setPosition(lastServo2Position);
            lastWrittenServo2Position = lastServo2Position;
        }
    }

    private static boolean isAngleSafe(double angleDeg) {
        double basePosition = 0.5
                + TURRET_ANGLE_SIGN * angleDeg * TURRET_GEAR_RATIO / TURRET_SERVO_RANGE_DEG
                + TURRET_SERVO_OFFSET;
        double servo1Position = basePosition + TURRET_SERVO_INTERLOCK_OFFSET;
        double servo2Position = basePosition - TURRET_SERVO_INTERLOCK_OFFSET;
        return Double.isFinite(angleDeg)
                && angleDeg >= TURRET_MIN_SAFE_ANGLE
                && angleDeg <= TURRET_MAX_SAFE_ANGLE
                && servo1Position >= 0.01
                && servo1Position <= 0.99
                && servo2Position >= 0.01
                && servo2Position <= 0.99;
    }

    private static double quantize(double position) {
        return Math.round(position / SERVO_POSITION_QUANTUM) * SERVO_POSITION_QUANTUM;
    }

    /**
     * Selects a physical servo target for a circular angle. Small crossings
     * just beyond a mechanical endpoint hold that endpoint. Once the target is
     * farther past the endpoint than the hysteresis, the turret takes the long
     * but reachable path through its range; the slew limiter controls that move.
     */
    private static double chooseServoReachableTarget(double wrappedTarget,
                                                     double nearestEquivalent) {
        double hysteresis = Math.max(0.0, TURRET_WRAP_HOLD_HYSTERESIS_DEG);
        if (nearestEquivalent > TURRET_MAX_SAFE_ANGLE) {
            if (nearestEquivalent - TURRET_MAX_SAFE_ANGLE <= hysteresis) {
                return TURRET_MAX_SAFE_ANGLE;
            }
            return wrappedTarget;
        }
        if (nearestEquivalent < TURRET_MIN_SAFE_ANGLE) {
            if (TURRET_MIN_SAFE_ANGLE - nearestEquivalent <= hysteresis) {
                return TURRET_MIN_SAFE_ANGLE;
            }
            return wrappedTarget;
        }
        return nearestEquivalent;
    }

    private static double turretX(double robotX, double headingDeg) {
        return robotX - TURRET_REAR_OFFSET_IN * Math.cos(Math.toRadians(headingDeg));
    }

    private static double turretY(double robotY, double headingDeg) {
        return robotY - TURRET_REAR_OFFSET_IN * Math.sin(Math.toRadians(headingDeg));
    }

    private double calculateDtSeconds() {
        long now = System.nanoTime();
        double dt = lastUpdateNanos == 0L ? 0.0 : (now - lastUpdateNanos) / 1e9;
        lastUpdateNanos = now;
        return dt;
    }

    private static double normalizeDeg(double angleDeg) {
        if (!Double.isFinite(angleDeg)) {
            return angleDeg;
        }
        angleDeg %= 360.0;
        if (angleDeg > 180.0) angleDeg -= 360.0;
        if (angleDeg < -180.0) angleDeg += 360.0;
        return angleDeg;
    }
}
