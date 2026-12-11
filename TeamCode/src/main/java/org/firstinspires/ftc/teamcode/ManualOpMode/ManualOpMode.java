package org.firstinspires.ftc.teamcode.ManualOpMode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Board;
import org.firstinspires.ftc.teamcode.Drive;
import org.firstinspires.ftc.teamcode.FlowerTaker;
import org.firstinspires.ftc.teamcode.Gate;
import org.firstinspires.ftc.teamcode.Imu;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Pinpoint;
import org.firstinspires.ftc.teamcode.Shoot;
import org.firstinspires.ftc.teamcode.Turret;

@TeleOp(name = "Manual OpMode", group = "Manual")
public class ManualOpMode extends OpMode {

    Board board = new Board();
    Drive drive = new Drive();
    FlowerTaker flowerTaker = new FlowerTaker();
    Gate gate = new Gate();
    Imu imu = new Imu();
    Intake intake = new Intake();
    Pinpoint pinpoint = new Pinpoint();
    Shoot shoot = new Shoot();
    Turret turret = new Turret();

    private boolean ONSHOOT = false;
    private ElapsedTime timer = new ElapsedTime();
    private double preTime = 0.0;

    @Override
    public void init() {
        board.init(hardwareMap);
        drive.init(hardwareMap);
        flowerTaker.init(hardwareMap);
        gate.init(hardwareMap);
        imu.init(hardwareMap);
        intake.init(hardwareMap);
        pinpoint.init(hardwareMap);
        shoot.init(hardwareMap);
        shoot.setShootMode(true);
        turret.init(hardwareMap);
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        pinpoint.update();
        double heading = imu.update();

        drive.update(gamepad1);
        flowerTaker.update();
        double velocity = shoot.update();
        turret.update();
        board.update();

        if(!ONSHOOT) {
            if(gamepad1.left_bumper) intake.intake();
            else if(gamepad1.left_trigger_pressed) intake.kick();
            else intake.stop();

            if(gamepad1.rightTriggerWasPressed()) {
                preTime = timer.seconds();
                ONSHOOT = true;
                intake.stop();
                gate.open();
            }
        }
        else {
            double curTime = timer.seconds();
            double dt = curTime - preTime;

            if(dt >= 0.6) {
                gate.close();
                intake.stop();
                ONSHOOT = false;
            }
            else if(dt >= 0.2) {
                intake.feed();
            }
        }

        if(gamepad1.yWasPressed()) flowerTaker.toggle();
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        if(gamepad1.dpad_up && gamepad1.dpad_down) board.resetFeed();
        else if(up) board.feedforward(true);
        else if(down) board.feedforward(false);

        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        if(gamepad1.dpad_left && gamepad1.dpad_right) turret.resetFeed();
        else if(left) turret.feedforward(true);
        else if(right) turret.feedforward(false);

        telemetry.addData("Distance (in)", "%.2f", Shoot.distance);
        telemetry.addData("Flywheel target / actual (ticks/s)", "%.0f / %.1f", shoot.getTargetVelocity(), velocity);
        telemetry.addData("Board position (0..1)", "%.3f", board.getPosition());
        telemetry.addData("Board feed", "%+.3f", board.getFeed());
        telemetry.addData("Turret feed (deg)", "%+.1f", turret.getFeed());
        telemetry.addData("X / Y (in)", "%.2f / %.2f", Pinpoint.pp.getPosX(DistanceUnit.INCH), Pinpoint.pp.getPosY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", "%.1f", Pinpoint.pp.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        shoot.stop();
        intake.stop();
        gate.close();
        flowerTaker.closetheTaker();
        ONSHOOT = false;
    }
}
