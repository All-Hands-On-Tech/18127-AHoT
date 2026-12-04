package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Driver 1: left stick drive, right stick turn, right trigger intake 1,
 * right bumper intake 2, Y toggles the shooter.
 * Driver 2: A snap heading, B snap heading and move to reference,
 * hold X to move the flower ramp down, hold Y to move it up.
 */
@TeleOp(name = "Drive: New Robot", group = "Main")
public class NewRobotDrive extends OpMode {
    private Follower follower;
    private RobotHardware hardware;
    private Relocalizer relocalizer;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private FlowerMech flower;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);
        hardware = new RobotHardware(hardwareMap);
        relocalizer = new Relocalizer(follower);
        intake = new Intake(hardware);
        shooter = new Shooter(hardware);
        turret = new Turret(hardware);
        flower = new FlowerMech(hardware);

        String missing = hardware.missingDevices();
        if (!missing.isEmpty()) telemetry.addData("Missing devices", missing);
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();

        updateRelocalize();
        updateDrive();
        updateMechanisms();
        updateTelemetry();
    }

    private void updateRelocalize() {
        if (gamepad2.aWasPressed()) relocalizer.snapHeading();
        if (gamepad2.bWasPressed()) relocalizer.snapHeadingAndMoveToReference();
    }

    // Robot-centric drive
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y * RobotConstants.DRIVE_SPEED_SCALE;
        double strafe = -gamepad1.left_stick_x * RobotConstants.STRAFE_SPEED_SCALE;
        double turn = -gamepad1.right_stick_x * RobotConstants.TURN_SPEED_SCALE;
        follower.manual(new DrivePowers(forward, strafe, turn));
    }

    private void updateMechanisms() {
        intake.update(gamepad1.right_trigger > RobotConstants.TRIGGER_THRESHOLD,
                gamepad1.right_bumper);

        if (gamepad1.yWasPressed()) shooter.toggle();
        shooter.update();

        turret.update(follower.pose());
        flower.update(gamepad2.x, gamepad2.y);
    }

    private void updateTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Pose", String.format("(%.1f, %.1f, %.1f deg)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Shooter", shooter.isEnabled() ? "ON" : "OFF");
        telemetry.addData("Turret angle (deg)", Math.toDegrees(turret.getAngle()));
        telemetry.addData("Turret error (deg)", Math.toDegrees(turret.getError()));
        telemetry.addData("graph/shooter_target", shooter.isEnabled() ? RobotConstants.SHOOTER_TARGET_VELOCITY : 0.0);
        telemetry.addData("graph/shooter_velocity", shooter.getVelocity());
        telemetry.addData("graph/shooter_power", shooter.getPower());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
        if (flower != null) flower.stop();
    }
}
