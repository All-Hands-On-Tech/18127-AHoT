package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.auxiliary.Blocker;
import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

// init: B = red, X = blue
// driver 1: left stick drive (field centric), right stick turn, LB intake stage 1, RB stage 2,
//   RT shooter, LT runs intake backwards
// driver 2: dpad up toggles tracking, dpad left/right trims aim (or moves turret if tracking is off),
//   hold X flower down, hold A blocker open, dpad down relocalize, RB squares heading to 90 (be against a wall)
// tuning is on dashboard pages 00-06


@TeleOp(name = "Drive: New Robot", group = "Main")
@SuppressWarnings("unused")
public class NewRobotDrive extends OpMode {
    private RobotHardware hardware;
    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private FlowerMech flower;
    private Blocker blocker;
    private String missing = "";

    private Alliance alliance = Alliance.RED;
    private boolean startFromAuto;
    private boolean turretTracking = true;
    private boolean lastDpadUp;
    private final com.qualcomm.robotcore.util.ElapsedTime shootTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    private boolean lastDpadLeft;
    private boolean lastDpadRight;
    private boolean lastSquareHeading;
    private boolean headingJustSquared;
    private boolean lastRelocalize;
    private boolean justRelocalized;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        hardware = new RobotHardware(hardwareMap);
        // made after RobotHardware so pedro sets up the motors last
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardware);
        shooter = new Shooter(hardware);
        turret = new Turret(hardware);
        flower = new FlowerMech(hardware);
        blocker = new Blocker(hardware);

        missing = hardware.missingDevices();
        alliance = OpModeStorage.alliance;
        applyStartPose();
    }

    @Override
    public void init_loop() {
        Alliance picked = alliance;
        if (gamepad1.b || gamepad2.b) picked = Alliance.RED;
        if (gamepad1.x || gamepad2.x) picked = Alliance.BLUE;
        if (picked != alliance) {
            alliance = picked;
            OpModeStorage.alliance = alliance;
            applyStartPose();
        }

        follower.update();
        showMissing();
        telemetry.addData("ALLIANCE (B = red, X = blue)", alliance);
        telemetry.addData("Start pose from", startFromAuto
                ? String.format(Locale.US, "Auto (stopped %.0f s ago)", OpModeStorage.endPoseAgeSeconds())
                : "Dashboard default for " + alliance);
        telemetry.addData("Turret zero", turret.zeroCameFromHandoff()
                ? "kept from last run" : "set now - turret must be centered");
        telemetry.addData("Driver 2", driver2Connected()
                ? "connected" : "NOT CONNECTED - press Start+B on the controller");
        showPose(follower.pose());
        telemetry.update();
    }

    @Override
    public void start() {
        applyStartPose(); // picks up any Dashboard changes made during init
    }

    @Override
    public void loop() {
        updateDrive();
        Pose pose = follower.pose();
        pose = updateHeadingSquare(pose);
        pose = updateAllianceRelocalization(pose);
        updateMechanisms(pose);
        updateTelemetry(pose);
    }

    // start at the auto end pose if auto just ran, otherwise the alliance default
    private void applyStartPose() {
        Pose fromAuto = OpModeStorage.freshEndPose(DriveConfig.AUTO_HANDOFF_MAX_AGE_S);
        startFromAuto = fromAuto != null;
        if (startFromAuto) {
            follower.setPose(fromAuto);
        } else if (alliance == Alliance.BLUE) {
            follower.setPose(new Pose(DriveConfig.BLUE_START_X, DriveConfig.BLUE_START_Y,
                    Math.toRadians(DriveConfig.BLUE_START_HEADING_DEG)));
        } else {
            follower.setPose(new Pose(DriveConfig.RED_START_X, DriveConfig.RED_START_Y,
                    Math.toRadians(DriveConfig.RED_START_HEADING_DEG)));
        }
    }

    // field centric drive
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y * DriveConfig.SPEED_FORWARD;
        double lateral = gamepad1.left_stick_x * DriveConfig.SPEED_STRAFE;
        double turn = gamepad1.right_stick_x * DriveConfig.SPEED_TURN;

        // offset heading so forward is the way the driver faces
        double forwardDeg = alliance == Alliance.BLUE
                ? DriveConfig.FIELD_FORWARD_DEG_BLUE : DriveConfig.FIELD_FORWARD_DEG_RED;
        double heading = follower.pose().heading() - Math.toRadians(forwardDeg);

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, heading);
        follower.manual(powers);
        follower.update();
    }

    // driver 2 RB: snap heading to the nearest 90, push against a wall first
    private Pose updateHeadingSquare(Pose pose) {
        boolean pressed = gamepad2.right_bumper && !lastSquareHeading;
        lastSquareHeading = gamepad2.right_bumper;
        if (!pressed) return pose;

        double quarterTurn = Math.PI / 2.0;
        double squared = Math.round(pose.heading() / quarterTurn) * quarterTurn;
        Pose fixed = new Pose(pose.x(), pose.y(), squared);
        follower.setPose(fixed);
        headingJustSquared = true;
        justRelocalized = false;
        gamepad2.rumble(150);
        return fixed;
    }

    // driver 2 dpad down: reset to the wall point and snap heading to 90
    private Pose updateAllianceRelocalization(Pose pose) {
        boolean pressed = gamepad2.dpad_down && !lastRelocalize;
        lastRelocalize = gamepad2.dpad_down;
        if (!pressed) return pose;

        double x = alliance == Alliance.BLUE
                ? DriveConfig.BLUE_RELOCALIZE_X : DriveConfig.RED_RELOCALIZE_X;
        double y = alliance == Alliance.BLUE
                ? DriveConfig.BLUE_RELOCALIZE_Y : DriveConfig.RED_RELOCALIZE_Y;
        double quarterTurn = Math.PI / 2.0;
        double squared = Math.round(pose.heading() / quarterTurn) * quarterTurn;
        Pose fixed = new Pose(x, y, squared);
        follower.setPose(fixed);
        justRelocalized = true;
        headingJustSquared = false;
        gamepad2.rumble(150);
        return fixed;
    }

    private void updateMechanisms(Pose pose) {
        boolean shooterOn = gamepad1.right_trigger > ShooterConfig.TRIGGER_THRESHOLD;
        if (shooterOn && !shooter.isEnabled()) shootTimer.reset();
        shooter.setEnabled(shooterOn);
        shooter.update();

        // holding RT spins up, then after FEED_DELAY runs both intake stages to feed
        boolean autoFeed = shooterOn && shootTimer.seconds() >= ShooterConfig.FEED_DELAY;

        if (gamepad1.left_trigger > IntakeConfig.TRIGGER_DEADBAND) {
            intake.update(-1.0); // eject: both stages backwards
        } else {
            intake.update(gamepad1.left_bumper || autoFeed ? 1.0 : 0.0,
                    gamepad1.right_bumper || autoFeed ? 1.0 : 0.0, shooterOn);
        }

        if (gamepad2.dpad_up && !lastDpadUp) {
            turretTracking = !turretTracking;
            turret.clearFault();
        }
        if (turretTracking) {
            if (gamepad2.dpad_left && !lastDpadLeft) turret.nudgeAimTrimDeg(-TurretConfig.AIM_TRIM_STEP_DEG);
            if (gamepad2.dpad_right && !lastDpadRight) turret.nudgeAimTrimDeg(TurretConfig.AIM_TRIM_STEP_DEG);
            turret.track(pose.x(), pose.y(), pose.heading(), alliance);
        } else {
            turret.manual(gamepad2.dpad_left, gamepad2.dpad_right);
        }
        lastDpadUp = gamepad2.dpad_up;
        lastDpadLeft = gamepad2.dpad_left;
        lastDpadRight = gamepad2.dpad_right;
        flower.setDown(gamepad2.x);
        blocker.setOpen(gamepad2.a);
    }

    private void updateTelemetry(Pose pose) {
        showMissing();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Driver 2", driver2Connected() ? "connected" : "NOT CONNECTED - press Start+B on it");
        showPose(pose);
        if (headingJustSquared) telemetry.addLine("Heading squared to nearest 90 (gamepad 2 right bumper)");
        if (justRelocalized) telemetry.addLine("Alliance wall point relocalized (gamepad 2 dpad down)");
        telemetry.addData("Blocker (hold A, driver 2)", blocker.isOpen() ? "OPEN" : "closed");
        telemetry.addData("Flower (hold X, driver 2)", flower.isDown() ? "DOWN" : "up");

        telemetry.addData("Turret (dpad up)", turretStatus());
        if (turretTracking && turret.getFault() != null) telemetry.addLine("!! TURRET FAULT: " + turret.getFault());
        if (turretTracking) {
            telemetry.addData("Tracking hive / distance", String.format(Locale.US, "%d / %.1f in",
                    turret.getHive(), turret.getHiveDistanceIn()));
            telemetry.addData("Aim desired / error / trim (deg)", String.format(Locale.US, "%+.1f / %+.1f / %+.1f",
                    turret.getDesiredAngleDeg(), turret.getAimErrorDeg(), turret.getAimTrimDeg()));
        }
        telemetry.addData("Turret angle deg (+ = right) / ticks", String.format(Locale.US, "%+.1f / %+d",
                turret.getTurretAngleDeg(), turret.getEncoderTicks()));
        if (turret.atLimit()) telemetry.addLine("Turret at rotation limit");
        telemetry.addData("Turret speed deg/s (tune feedforward)", String.format(Locale.US, "%+.1f",
                turret.getTurretSpeedDegPerSec()));
        telemetry.addData("Turret power L/R", String.format(Locale.US, "%+.2f / %+.2f",
                turret.getLeftPower(), turret.getRightPower()));

        telemetry.addData("Intake stage 1 (hold LB)", stageStatus(hardware.intakeStage1, intake.getStage1Power()));
        telemetry.addData("Intake stage 2 (hold RB)", stageStatus(hardware.intakeStage2, intake.getStage2Power()));
        telemetry.addData("Shooter (hold RT)", String.format(Locale.US,
                shooter.isEnabled() ? "ON - %.0f/%.0f/%.0f RPM (L/R/target)"
                        : "OFF - %.0f/%.0f/%.0f RPM (L/R/target)",
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.getTargetRpm()));
        telemetry.addData("Shooter power L/R / balance", String.format(Locale.US, "%.2f / %.2f / %+.3f",
                shooter.getLeftPower(), shooter.getRightPower(), shooter.getBalanceTrim()));

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Robot X (in)", pose.x());
        packet.put("Robot Y (in)", pose.y());
        packet.put("Robot Heading (deg)", Math.toDegrees(pose.heading()));
        packet.put("Turret Angle (deg)", turret.getTurretAngleDeg());
        packet.put("Turret Desired (deg)", turret.getDesiredAngleDeg());
        packet.put("Turret Aim Error (deg)", turret.getAimErrorDeg());
        packet.put("Turret Target X (in)", turret.getHiveX());
        packet.put("Turret Target Y (in)", turret.getHiveY());
        packet.put("PID P", TurretConfig.PID_P);
        packet.put("PID I", TurretConfig.PID_I);
        packet.put("PID D", TurretConfig.PID_D);

        double fieldX = pose.x() - 72.0;
        double fieldY = pose.y() - 72.0;
        double targetFieldX = turret.getHiveX() - 72.0;
        double targetFieldY = turret.getHiveY() - 72.0;

        Canvas field = packet.fieldOverlay();
        field.setStrokeWidth(1);
        field.setStroke("#3F51B5");
        field.strokeCircle(fieldX, fieldY, 9.0);
        double headingEndX = fieldX + 12.0 * Math.cos(pose.heading());
        double headingEndY = fieldY + 12.0 * Math.sin(pose.heading());
        field.strokeLine(fieldX, fieldY, headingEndX, headingEndY);

        double turretHeading = pose.heading()
                + Math.toRadians(TurretConfig.SHOOTER_ZERO_DEG)
                - Math.toRadians(turret.getTurretAngleDeg());
        double turretEndX = fieldX + 18.0 * Math.cos(turretHeading);
        double turretEndY = fieldY + 18.0 * Math.sin(turretHeading);
        field.setStroke("#00BCD4");
        field.strokeLine(fieldX, fieldY, turretEndX, turretEndY);

        if (turretTracking && turret.getHive() != 0) {
            field.setStroke("#FF5722");
            field.strokeCircle(targetFieldX, targetFieldY, 3.0);
            field.strokeLine(fieldX, fieldY, targetFieldX, targetFieldY);
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        telemetry.update();
    }

    private String turretStatus() {
        if (!turretTracking) return "MANUAL (dpad left/right)";
        if (!turret.canTrack()) return "NEEDS turret encoder";
        if (turret.getFault() != null) return "FAULT - press dpad up twice to retry";
        return turret.isAimed() ? "TRACKING - on target" : "TRACKING - aiming";
    }

    // pedro pose, inches and degrees
    private void showPose(Pose pose) {
        telemetry.addData("Robot X / Y (in)", String.format(Locale.US, "%+.1f / %+.1f", pose.x(), pose.y()));
        telemetry.addData("Robot heading (deg, + = left)", String.format(Locale.US, "%+.1f",
                Math.toDegrees(pose.heading())));
    }

    private void showMissing() {
        if (!missing.isEmpty()) telemetry.addLine("!! NOT IN ROBOT CONFIG: " + missing);
    }

    private boolean driver2Connected() {
        return gamepad2.getGamepadId() != Gamepad.ID_UNASSOCIATED;
    }

    // commanded power and actual current, 0 A means a wiring problem
    private static String stageStatus(DcMotorEx motor, double power) {
        if (motor == null) return "NOT IN ROBOT CONFIG";
        if (Math.abs(power) < 0.01) return "off";
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        return String.format(Locale.US, "%+.2f  %.1f A%s", power, amps,
                amps < 0.05 ? "   NO POWER - check wire/port" : "");
    }

    @Override
    public void stop() {
        if (hardware != null) {
            if (hardware.frontLeft != null) hardware.frontLeft.setPower(0.0);
            if (hardware.frontRight != null) hardware.frontRight.setPower(0.0);
            if (hardware.backLeft != null) hardware.backLeft.setPower(0.0);
            if (hardware.backRight != null) hardware.backRight.setPower(0.0);
        }
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
        if (flower != null) flower.stop();
        if (blocker != null) blocker.stop();
    }
}
