package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Auto.TimeConstants;

public class Board {
    private Servo board;

    public static final double BOARD_INIT_POSITION = 0.94;
    public static final double BOARD_MIN_POSITION = 0.57;
    public static final double STATIC_POSITION = 0.895;
    // 沿用原补偿测试的下降量，独立于 Static 固定板位。
    public static final double COMPENSATION_START_POSITION = 0.930;
    public static final double COMPENSATION_END_POSITION = 0.800;
    private static final double SHOT_DROP = COMPENSATION_START_POSITION - COMPENSATION_END_POSITION;
    private double fixedPosition;
    private double basePosition;
    private double feed = 0.0;

    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, BOARD_INIT_POSITION);
    }

    public void init(HardwareMap hardwareMap, double initialPosition) {
        board = hardwareMap.get(Servo.class, "board");
        fixedPosition = clipPosition(initialPosition);
        basePosition = fixedPosition;
        restore();
        feed = 0.0;
    }

    public static double clipPosition(double position) {
        return Double.isFinite(position) ? Range.clip(position, BOARD_MIN_POSITION, BOARD_INIT_POSITION)
                : BOARD_INIT_POSITION;
    }

    public void update() {
        update(0.0);
    }

    public void update(double shotSeconds) {
        double distance = Shoot.distance();
        basePosition = clipPosition(Shoot.boardPositionAt(distance) + feed);
        double end = distance <= 20.0 ? BOARD_MIN_POSITION : basePosition - SHOT_DROP;
        updateCompensation(shotSeconds, TimeConstants.SHOOT_WAIT, end);
    }

    // Static 沿用初始化时的板位，不跟随定位距离。
    public void updateFixed(double shotSeconds) {
        basePosition = fixedPosition;
        updateCompensation(shotSeconds, TimeConstants.SHOOT_WAIT, basePosition - SHOT_DROP);
    }

    // 与闸门共用计时。先限制终点再插值，近距离也用完整的送球时间。
    public void updateCompensation(double shotSeconds, double shootWait, double endPosition) {
        double delay = TimeConstants.SHOOT_FEED_DELAY;
        if (shotSeconds > delay && shotSeconds < shootWait) {
            double end = Math.min(basePosition, clipPosition(endPosition));
            double progress = (shotSeconds - delay) / (shootWait - delay);
            board.setPosition(basePosition + (end - basePosition) * progress);
        } else {
            restore();
        }
    }

    public void restore() {
        board.setPosition(basePosition);
    }

    public void feedforward(boolean addsub) {
        feed += addsub ? 0.02 : -0.02;
        double travel = BOARD_INIT_POSITION - BOARD_MIN_POSITION;
        feed = Range.clip(feed, -travel, travel);
    }

    public void resetFeed() {
        feed = 0.0;
    }

    public double getFeed() {
        return feed;
    }

    public double getPosition() {
        return board.getPosition();
    }
}
