package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.auxiliary.Blocker;
import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.Locale;

/**
 * Driver 1: left stick drive, right stick turn, right trigger intake in,
 * left trigger intake out, right bumper shooter on.
 * Driver 1: dpad down relocalizes to (133.75, 5.75).
 * Driver 2: dpad up toggles closest-point tracking, dpad left/right trims the tracked aim
 * (manual left/right turret control when tracking is off), X flower down,
 * Y flower up, A toggles the blocker up/down.
 * Tuning lives in the Dashboard config pages 00 through 06.
 */
@TeleOp(name = "Drive: New Robot", group = "Main")
@SuppressWarnings("unused")
public class NewRobotDrive extends OpMode {
    private RobotHardware hardware;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private FlowerMech flower;
    private Blocker blocker;
    private String missing = "";
    private boolean turretTracking = true;
    private boolean lastDpadUp;
    private boolean lastDpadLeft;
    private boolean lastDpadRight;
    private boolean lastDpadDown;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hardware = new RobotHardware(hardwareMap);
        intake = new Intake(hardware);
        shooter = new Shooter(hardware);
        turret = new Turret(hardware);
        flower = new FlowerMech(hardware);
        blocker = new Blocker(hardware);

        missing = hardware.missingDevices();
    }

    @Override
    public void init_loop() {
        showMissing();
        telemetry.addData("Driver 2", driver2Connected()
                ? "connected" : "NOT CONNECTED - press Start+B on the controller");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (hardware.pinpoint != null) hardware.pinpoint.update();
        updateDrive();
        updateMechanisms();
        updateTelemetry();
    }

    // Robot-centric drive
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y * DriveConfig.SPEED_FORWARD;
        double strafe = -gamepad1.left_stick_x * DriveConfig.SPEED_STRAFE;
        double turn = -gamepad1.right_stick_x * DriveConfig.SPEED_TURN;

        double frontLeft = forward + strafe + turn;
        double frontRight = forward - strafe - turn;
        double backLeft = forward - strafe + turn;
        double backRight = forward + strafe - turn;

        double max = Math.max(1.0, Math.max(Math.abs(frontLeft), Math.max(Math.abs(frontRight),
                Math.max(Math.abs(backLeft), Math.abs(backRight)))));

        RobotHardware.setReversed(hardware.frontLeft, DriveConfig.REVERSE_FRONT_LEFT);
        RobotHardware.setReversed(hardware.frontRight, DriveConfig.REVERSE_FRONT_RIGHT);
        RobotHardware.setReversed(hardware.backLeft, DriveConfig.REVERSE_BACK_LEFT);
        RobotHardware.setReversed(hardware.backRight, DriveConfig.REVERSE_BACK_RIGHT);
        setDrivePower(frontLeft / max, frontRight / max, backLeft / max, backRight / max);
    }

    private void updateMechanisms() {
        if (gamepad1.dpad_down && !lastDpadDown && hardware.pinpoint != null) {
            Pose2D currentPose = hardware.pinpoint.getPosition();
            hardware.pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 133.75, 5.75,
                    AngleUnit.DEGREES, currentPose.getHeading(AngleUnit.DEGREES)));
        }
        lastDpadDown = gamepad1.dpad_down;

        double trigger = gamepad1.right_trigger - gamepad1.left_trigger;
        double intakeCommand = 0.0;
        if (trigger > IntakeConfig.TRIGGER_DEADBAND) intakeCommand = 1.0;
        if (trigger < -IntakeConfig.TRIGGER_DEADBAND) intakeCommand = -1.0;
        intake.update(intakeCommand);

        shooter.setEnabled(gamepad1.right_bumper);
        shooter.update();

        if (gamepad2.dpad_up && !lastDpadUp) turretTracking = !turretTracking;
        if (turretTracking) {
            if (gamepad2.dpad_left && !lastDpadLeft) turret.nudgeAimTrimDeg(-TurretConfig.AIM_TRIM_STEP_DEG);
            if (gamepad2.dpad_right && !lastDpadRight) turret.nudgeAimTrimDeg(TurretConfig.AIM_TRIM_STEP_DEG);
            turret.update(false, false, true);
        } else {
            turret.update(gamepad2.dpad_left, gamepad2.dpad_right, false);
        }
        lastDpadUp = gamepad2.dpad_up;
        lastDpadLeft = gamepad2.dpad_left;
        lastDpadRight = gamepad2.dpad_right;
        flower.update(gamepad2.x, gamepad2.y);
        blocker.update(gamepad2.a);
    }

    private void updateTelemetry() {
        showMissing();
        telemetry.addData("Driver 2", driver2Connected() ? "connected" : "NOT CONNECTED - press Start+B on it");
        telemetry.addData("Blocker (A)", blocker.isUp() ? "UP" : "DOWN");
        telemetry.addData("Flower (X down, Y up)", flower.isDown() ? "DOWN" : "UP");
        telemetry.addData("Turret power L/R (dpad)",
                String.format(Locale.US, "%+.2f / %+.2f", turret.getLeftPower(), turret.getRightPower()));
        showPosition();
        telemetry.addData("Turret tracking (dpad up)", !turretTracking ? "OFF (manual L/R)"
                : turret.canHoldPosition() ? (turret.isHolding() ? "TRACKING" : "AIMING")
                : "NEEDS pinpoint + turret encoder");
        telemetry.addData("Turret aim trim (dpad L/R)", String.format(Locale.US, "%+.2f deg", turret.getAimTrimDeg()));
        telemetry.addData("Turret angle deg (+ = right) / encoder ticks", String.format(Locale.US, "%+.1f / %+d",
                turret.getTurretAngleDeg(), turret.getEncoderTicks()));
        telemetry.addData("Turret aim error deg", String.format(Locale.US, "%+.1f", turret.getAimErrorDeg()));
        telemetry.addData("Intake stage 1", stageStatus(hardware.intakeStage1, intake.getStage1Power()));
        telemetry.addData("Intake stage 2", stageStatus(hardware.intakeStage2, intake.getStage2Power()));
        telemetry.addData("Shooter (hold RB)", shooter.isEnabled() ? "ON" : "OFF");
        telemetry.update();
    }

    /** Where the Pinpoint thinks the robot is: X/Y in inches from the start point, heading in degrees (+ = left). */
    private void showPosition() {
        if (hardware.pinpoint == null) {
            telemetry.addData("Robot position", "NO PINPOINT in robot config");
            return;
        }
        Pose2D pose = hardware.pinpoint.getPosition();
        telemetry.addData("Robot X / Y (in)", String.format(Locale.US, "%+.1f / %+.1f",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH)));
        telemetry.addData("Robot heading (deg, + = left)", String.format(Locale.US, "%+.1f", pose.getHeading(AngleUnit.DEGREES)));
    }

    private void showMissing() {
        if (!missing.isEmpty()) telemetry.addLine("!! NOT IN ROBOT CONFIG: " + missing);
    }

    private boolean driver2Connected() {
        return gamepad2.getGamepadId() != Gamepad.ID_UNASSOCIATED;
    }

    /** Power asked for, plus the current the hub really measures (0 A means a wire/port problem). */
    private static String stageStatus(DcMotorEx motor, double power) {
        if (motor == null) return "NOT IN ROBOT CONFIG";
        if (Math.abs(power) < 0.01) return "off";
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        return String.format(Locale.US, "%+.2f  %.1f A%s", power, amps,
                amps < 0.05 ? "   NO POWER - check wire/port" : "");
    }

    private void setDrivePower(double frontLeft, double frontRight, double backLeft, double backRight) {
        if (hardware.frontLeft != null) hardware.frontLeft.setPower(Range.clip(frontLeft, -1.0, 1.0));
        if (hardware.frontRight != null) hardware.frontRight.setPower(Range.clip(frontRight, -1.0, 1.0));
        if (hardware.backLeft != null) hardware.backLeft.setPower(Range.clip(backLeft, -1.0, 1.0));
        if (hardware.backRight != null) hardware.backRight.setPower(Range.clip(backRight, -1.0, 1.0));
    }

    @Override
    public void stop() {
        if (hardware != null) setDrivePower(0.0, 0.0, 0.0, 0.0);
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
        if (flower != null) flower.stop();
        if (blocker != null) blocker.stop();
    }
}
