package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Two continuous servos. D-pad left or right turns them; let go and they hold position. */
public class Turret {
    private final CRServo left;
    private final CRServo right;
    private final DcMotorEx encoder;
    private final GoBildaPinpointDriver pinpoint;
    private final int encoderStartTicks;
    private double leftPower;
    private double rightPower;
    private boolean trackingReferenceActive;
    private double trackingReferenceTurretDeg;
    private double trackingReferenceTargetDeg;
    private double trackingTrimDeg;
    private double aimErrorDeg;
    private double aimPower;
    private double lastAimPowerTimeSec;
    private int trackedTargetIndex = -1;
    private double trackedTargetX;
    private double trackedTargetY;

    public Turret(RobotHardware hardware) {
        left = hardware.turretServoLeft;
        right = hardware.turretServoRight;
        encoder = hardware.turretEncoder;
        pinpoint = hardware.pinpoint;
        encoderStartTicks = encoder != null ? encoder.getCurrentPosition() : 0;
        lastAimPowerTimeSec = System.nanoTime() / 1.0e9;
    }

    public void update(boolean dpadLeft, boolean dpadRight) {
        update(dpadLeft, dpadRight, false);
    }

    public void update(boolean dpadLeft, boolean dpadRight, boolean trackTarget) {
        if (dpadLeft || dpadRight) {
            double power = 0.0;
            if (dpadLeft && !dpadRight) power = -TurretConfig.MANUAL_POWER;
            if (dpadRight && !dpadLeft) power = TurretConfig.MANUAL_POWER;
            trackingReferenceActive = false;
            aimErrorDeg = 0.0;
            aimPower = power;
            setPower(power);
            return;
        }

        if (!trackTarget) {
            trackingReferenceActive = false;
            aimErrorDeg = 0.0;
            aimPower = 0.0;
            setPower(0.0);
            return;
        }

        updateTracking();
    }

    public void updateTracking() {
        if (!canHoldPosition()) {
            aimErrorDeg = 0.0;
            aimPower = 0.0;
            setPower(0.0);
            return;
        }

        Pose2D pose = pinpoint.getPosition();
        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        selectClosestTarget(robotX, robotY);

        double headingDeg = pose.getHeading(AngleUnit.DEGREES);
        double bearingDeg = Math.toDegrees(Math.atan2(trackedTargetY - robotY,
                trackedTargetX - robotX));
        double targetRelativeDeg = normalizeAngleDeg(bearingDeg - headingDeg);

        if (!trackingReferenceActive) {
            trackingReferenceActive = true;
            trackingReferenceTurretDeg = getTurretAngleDeg();
            trackingReferenceTargetDeg = targetRelativeDeg;
        }

        double desiredTurretDeg = trackingReferenceTurretDeg
                + (targetRelativeDeg - trackingReferenceTargetDeg)
                + trackingTrimDeg;
        aimErrorDeg = desiredTurretDeg - getTurretAngleDeg();

        double power = 0.0;
        if (Math.abs(aimErrorDeg) > TurretConfig.AIM_DEADBAND_DEG) {
            power = aimErrorDeg * TurretConfig.AIM_STRENGTH;
        }

        double maxPower = Math.max(0.0, TurretConfig.AIM_MAX_POWER);
        power = Math.copySign(Math.min(Math.abs(power), maxPower), power);
        power = smoothAimPower(power);
        setPower(power);
    }

    private void selectClosestTarget(double robotX, double robotY) {
        double target1X = 84.75;
        double target1Y = 55.75;
        double target2X = 83.75;
        double target2Y = 82.75;

        double distance1 = (robotX - target1X) * (robotX - target1X)
                + (robotY - target1Y) * (robotY - target1Y);
        double distance2 = (robotX - target2X) * (robotX - target2X)
                + (robotY - target2Y) * (robotY - target2Y);

        int nextIndex = distance1 <= distance2 ? 1 : 2;
        if (trackedTargetIndex != nextIndex) {
            trackingReferenceActive = false;
            trackedTargetIndex = nextIndex;
        }
        if (nextIndex == 1) {
            trackedTargetX = target1X;
            trackedTargetY = target1Y;
        } else {
            trackedTargetX = target2X;
            trackedTargetY = target2Y;
        }
    }

    private double smoothAimPower(double target) {
        double now = System.nanoTime() / 1.0e9;
        double elapsed = now - lastAimPowerTimeSec;
        lastAimPowerTimeSec = now;
        if (elapsed < 0.0) elapsed = 0.0;

        double maxChange = Math.max(0.0, TurretConfig.AIM_SMOOTHNESS) * elapsed;
        double delta = target - aimPower;
        if (delta > maxChange) delta = maxChange;
        if (delta < -maxChange) delta = -maxChange;
        aimPower += delta;
        return aimPower;
    }

    private void setPower(double power) {
        leftPower = power;
        rightPower = TurretConfig.RIGHT_REVERSED ? -power : power;
        if (left != null) left.setPower(leftPower);
        if (right != null) right.setPower(rightPower);
    }

    private static double normalizeAngleDeg(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    public boolean canHoldPosition() {
        return encoder != null && pinpoint != null;
    }

    public boolean isHolding() {
        return trackingReferenceActive && Math.abs(aimErrorDeg) <= TurretConfig.AIM_DEADBAND_DEG;
    }

    public void nudgeAimTrimDeg(double deltaDeg) {
        trackingTrimDeg += deltaDeg;
    }

    public void nudgeHoldOffsetDeg(double deltaDeg) {
        nudgeAimTrimDeg(deltaDeg);
    }

    public double getAimTrimDeg() { return trackingTrimDeg; }
    public double getHoldOffsetDeg() { return trackingTrimDeg; }


    public double getTurretAngleDeg() {
        if (encoder == null || TurretConfig.ENCODER_TICKS_PER_REV == 0.0
                || TurretConfig.ENCODER_REVS_PER_TURRET_REV == 0.0) return 0.0;
        int ticks = encoder.getCurrentPosition() - encoderStartTicks;
        if (TurretConfig.ENCODER_REVERSED) ticks = -ticks;
        return ticks * 360.0
                / (TurretConfig.ENCODER_TICKS_PER_REV * TurretConfig.ENCODER_REVS_PER_TURRET_REV);
    }

    public int getEncoderTicks() {
        return encoder != null ? encoder.getCurrentPosition() : 0;
    }

    public double getHoldErrorDeg() { return aimErrorDeg; }
    public double getAimErrorDeg() { return aimErrorDeg; }
    public double getRobotSpinDegPerSec() { return 0.0; }
    public double getLeftPower() { return leftPower; }
    public double getRightPower() { return rightPower; }

    public void stop() {
        trackingReferenceActive = false;
        aimPower = 0.0;
        setPower(0.0);
    }
}
