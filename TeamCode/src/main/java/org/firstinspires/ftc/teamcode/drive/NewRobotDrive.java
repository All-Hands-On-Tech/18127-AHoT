package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.auxiliary.Blocker;
import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Driver 1: left stick drive, right stick turn, right trigger intake in,
 * left trigger intake out, right bumper shooter on.
 * Driver 2: dpad left/right turret, X flower down, Y flower up,
 * A blocker open, B blocker closed.
 */
@TeleOp(name = "Drive: New Robot", group = "Main")
public class NewRobotDrive extends OpMode {
    private RobotHardware hardware;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private FlowerMech flower;
    private Blocker blocker;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hardware = new RobotHardware(hardwareMap);
        intake = new Intake(hardware);
        shooter = new Shooter(hardware);
        turret = new Turret(hardware);
        flower = new FlowerMech(hardware);
        blocker = new Blocker(hardware);

        String missing = hardware.missingDevices();
        if (!missing.isEmpty()) telemetry.addData("Missing devices", missing);
        telemetry.update();
    }

    @Override
    public void loop() {
        updateDrive();
        updateMechanisms();
        updateTelemetry();
    }

    // Robot-centric drive
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y * RobotConstants.DRIVE_SPEED_SCALE;
        double strafe = -gamepad1.left_stick_x * RobotConstants.STRAFE_SPEED_SCALE;
        double turn = -gamepad1.right_stick_x * RobotConstants.TURN_SPEED_SCALE;

        double frontLeft = forward + strafe + turn;
        double frontRight = forward - strafe - turn;
        double backLeft = forward - strafe + turn;
        double backRight = forward + strafe - turn;

        double max = Math.max(1.0, Math.max(Math.abs(frontLeft), Math.max(Math.abs(frontRight),
                Math.max(Math.abs(backLeft), Math.abs(backRight)))));

        setDrivePower(frontLeft / max, frontRight / max, backLeft / max, backRight / max);
    }

    private void updateMechanisms() {
        double intakeCommand = gamepad1.right_trigger - gamepad1.left_trigger;
        if (Math.abs(intakeCommand) < RobotConstants.TRIGGER_THRESHOLD) intakeCommand = 0.0;
        intake.update(intakeCommand);

        shooter.setEnabled(gamepad1.right_bumper);
        shooter.update();

        turret.updateManual(gamepad2.dpad_left, gamepad2.dpad_right);
        flower.update(gamepad2.x, gamepad2.y);
        blocker.update(gamepad2.a, gamepad2.b);
    }

    private void updateTelemetry() {
        telemetry.addData("Shooter", shooter.isEnabled() ? "ON (RB hold)" : "OFF");
        telemetry.addData("Turret angle (deg)", Math.toDegrees(turret.getAngle()));
        telemetry.addData("graph/shooter_target", shooter.isEnabled() ? RobotConstants.SHOOTER_TARGET_VELOCITY : 0.0);
        telemetry.addData("graph/shooter_velocity", shooter.getVelocity());
        telemetry.addData("graph/shooter_power", shooter.getPower());
        telemetry.update();
    }

    private void setDrivePower(double frontLeft, double frontRight, double backLeft, double backRight) {
        if (hardware.frontLeft != null) hardware.frontLeft.setPower(Range.clip(frontLeft, -1.0, 1.0));
        if (hardware.frontRight != null) hardware.frontRight.setPower(Range.clip(frontRight, -1.0, 1.0));
        if (hardware.backLeft != null) hardware.backLeft.setPower(Range.clip(backLeft, -1.0, 1.0));
        if (hardware.backRight != null) hardware.backRight.setPower(Range.clip(backRight, -1.0, 1.0));
    }

    @Override
    public void stop() {
        setDrivePower(0.0, 0.0, 0.0, 0.0);
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
        if (flower != null) flower.stop();
        if (blocker != null) blocker.stop();
    }
}
