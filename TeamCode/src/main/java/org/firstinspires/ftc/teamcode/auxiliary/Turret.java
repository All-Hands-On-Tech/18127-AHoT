package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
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
    private boolean holdReferenceActive;
    private double holdReferenceAngleDeg;
    private double holdReferenceHeadingDeg;
    private double holdOffsetDeg;
    private double holdErrorDeg;
    private double robotSpinDegPerSec;
    private double holdPower;
    private double lastHoldPowerTimeSec;
    private double lastHeadingDeg;
    private double lastRawHeadingDeg;
    private double continuousHeadingDeg;
    private long lastHeadingTimeNanos;

    public Turret(RobotHardware hardware) {
        left = hardware.turretServoLeft;
        right = hardware.turretServoRight;
        encoder = hardware.turretEncoder;
        pinpoint = hardware.pinpoint;
        encoderStartTicks = encoder != null ? encoder.getCurrentPosition() : 0;
        double initialHeading = currentHeadingRawDeg();
        lastRawHeadingDeg = initialHeading;
        continuousHeadingDeg = initialHeading;
        lastHeadingDeg = continuousHeadingDeg;
        lastHeadingTimeNanos = System.nanoTime();
        lastHoldPowerTimeSec = System.nanoTime() / 1.0e9;
    }

    public void update(boolean dpadLeft, boolean dpadRight) {
        update(dpadLeft, dpadRight, false);
    }

    public void update(boolean dpadLeft, boolean dpadRight, boolean hold) {
        boolean manual = dpadLeft || dpadRight;
        if (manual) {
            double power = 0.0;
            if (dpadLeft && !dpadRight) power = -TurretConfig.POWER;
            if (dpadRight && !dpadLeft) power = TurretConfig.POWER;
            holdReferenceActive = false;
            holdErrorDeg = 0.0;
            holdPower = power;
            setPower(power);
            return;
        }

        if (!hold || !canHoldPosition()) {
            holdReferenceActive = false;
            holdErrorDeg = 0.0;
            robotSpinDegPerSec = 0.0;
            holdPower = 0.0;
            setPower(0.0);
            return;
        }

        updateRobotSpin();
        double currentHeading = continuousHeadingDeg;
        if (!holdReferenceActive) {
            holdReferenceAngleDeg = getTurretAngleDeg();
            holdReferenceHeadingDeg = currentHeading;
            holdReferenceActive = true;
        }

        double headingDelta = currentHeading - holdReferenceHeadingDeg;
        double desiredAngleDeg = holdReferenceAngleDeg + holdOffsetDeg + headingDelta;
        double turretAngleDeg = getTurretAngleDeg();
        holdErrorDeg = desiredAngleDeg - turretAngleDeg;

        double power = 0.0;
        if (Math.abs(holdErrorDeg) > TurretConfig.HOLD_DEADBAND_DEG) {
            double errorRad = Math.toRadians(holdErrorDeg);
            double spinRadPerSec = Math.toRadians(robotSpinDegPerSec);
            power = TurretConfig.HOLD_KP * errorRad + TurretConfig.HOLD_KFF * spinRadPerSec;

            double magnitude = Math.abs(power);
            if (magnitude > TurretConfig.HOLD_MAX_POWER) magnitude = TurretConfig.HOLD_MAX_POWER;
            if (magnitude > 0.0 && magnitude < TurretConfig.HOLD_MIN_POWER)
                magnitude = TurretConfig.HOLD_MIN_POWER;
            power = Math.copySign(magnitude, power);
        }
        power = smoothHoldPower(power);
        setPower(power);
    }

    private double smoothHoldPower(double target) {
        double now = System.nanoTime() / 1.0e9;
        double elapsed = now - lastHoldPowerTimeSec;
        lastHoldPowerTimeSec = now;
        if (elapsed < 0.0) elapsed = 0.0;
        double maxChange = Math.max(0.0, TurretConfig.HOLD_SLEW_PER_SEC) * elapsed;
        double delta = target - holdPower;
        if (delta > maxChange) delta = maxChange;
        if (delta < -maxChange) delta = -maxChange;
        holdPower += delta;
        return holdPower;
    }

    private void setPower(double power) {
        leftPower = power;
        rightPower = TurretConfig.RIGHT_REVERSED ? -power : power;
        if (left != null) left.setPower(leftPower);
        if (right != null) right.setPower(rightPower);
    }

    private void updateRobotSpin() {
        long now = System.nanoTime();
        double heading = updateContinuousHeadingDeg();
        double headingDelta = heading - lastHeadingDeg;
        double elapsedSeconds = (now - lastHeadingTimeNanos) / 1.0e9;
        double measuredSpin = elapsedSeconds > 0.0 ? headingDelta / elapsedSeconds : 0.0;
        double filter = Range.clip(TurretConfig.HEADING_RATE_FILTER, 0.0, 1.0);
        robotSpinDegPerSec = filter * measuredSpin + (1.0 - filter) * robotSpinDegPerSec;
        lastHeadingDeg = heading;
        lastHeadingTimeNanos = now;
    }

    private double updateContinuousHeadingDeg() {
        double rawHeading = currentHeadingRawDeg();
        double step = normalizeAngleDeg(rawHeading - lastRawHeadingDeg);
        continuousHeadingDeg += step;
        lastRawHeadingDeg = rawHeading;
        return continuousHeadingDeg;
    }

    private double currentHeadingRawDeg() {
        if (pinpoint == null) return 0.0;
        Pose2D pose = pinpoint.getPosition();
        return pose.getHeading(AngleUnit.DEGREES);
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
        return holdReferenceActive && Math.abs(holdErrorDeg) <= TurretConfig.HOLD_DEADBAND_DEG;
    }

    public void nudgeHoldOffsetDeg(double deltaDeg) {
        holdOffsetDeg += deltaDeg;
    }

    public double getHoldOffsetDeg() { return holdOffsetDeg; }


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

    public double getHoldErrorDeg() { return holdErrorDeg; }
    public double getRobotSpinDegPerSec() { return robotSpinDegPerSec; }
    public double getLeftPower() { return leftPower; }
    public double getRightPower() { return rightPower; }

    public void stop() {
        holdReferenceActive = false;
        holdPower = 0.0;
        setPower(0.0);
    }
}
