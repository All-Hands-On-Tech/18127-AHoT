package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// turret: 2 CR servos + through bore encoder
// manual() = dpad control, track() = aim at the closest hive using pedro's pose
// angle is in degrees, 0 is centered at init, positive is the way dpad right turns it
// heading is ccw positive so if the robot turns left the turret has to turn right
public class Turret {
    private final CRServo left;
    private final CRServo right;
    private final DcMotorEx encoder;
    private final int encoderZeroTicks;
    private final boolean zeroFromHandoff;

    private double leftPower;
    private double rightPower;

    // angle and speed
    private double angleDeg;
    private int rawTicks;
    private boolean haveAngle;
    private double lastAngleDeg;
    private double lastAngleSec;
    private double speedDegPerSec;

    // tracking
    private Alliance trackedAlliance;
    private int hive;                 // 0 = none yet, 1 or 2
    private double hiveX;
    private double hiveY;
    private double hiveDistanceIn;
    private double trimDeg;
    private double desiredDeg;
    private double aimErrorDeg;
    private boolean haveRate;
    private double lastBaseDesiredDeg;
    private double lastRateSec;
    private double targetRateDegPerSec;

    // pid
    private double pidIntegralDeg;
    private double previousPidErrorDeg;
    private double filteredDerivativeDegPerSec;
    private double lastPidSec;

    // tracking shuts off if the turret isnt moving the way we drive it
    private String fault;
    private boolean driving;
    private double driveSign;
    private double driveStartSec;
    private double driveStartDeg;

    public Turret(RobotHardware hardware) {
        left = hardware.turretServoLeft;
        right = hardware.turretServoRight;
        encoder = hardware.turretEncoder;

        int now = encoder != null ? encoder.getCurrentPosition() : 0;
        int zero = now;
        boolean fromHandoff = false;
        if (encoder != null && OpModeStorage.hasFreshTurretZero(TurretConfig.ZERO_HANDOFF_MAX_AGE_S)) {
            // last opmode might have left the turret turned, so keep its zero
            int saved = OpModeStorage.turretZeroTicks();
            if (Math.abs(angleFor(now - saved)) <= 360.0) {
                zero = saved;
                fromHandoff = true;
            }
        }
        encoderZeroTicks = zero;
        zeroFromHandoff = fromHandoff;
        if (encoder != null) OpModeStorage.saveTurretZero(encoderZeroTicks);
    }

    // manual

    // dpad control, call this or track() every loop
    public void manual(boolean dpadLeft, boolean dpadRight) {
        readSensors();
        driving = false;
        haveRate = false;
        aimErrorDeg = 0.0;
        pidIntegralDeg = 0.0;
        previousPidErrorDeg = 0.0;
        filteredDerivativeDegPerSec = 0.0;
        lastPidSec = 0.0;
        double power = 0.0;
        if (dpadLeft && !dpadRight) power = -TurretConfig.MANUAL_POWER;
        if (dpadRight && !dpadLeft) power = TurretConfig.MANUAL_POWER;
        setPower(power);
    }

    // tracking

    // aim at the closer hive, call every loop
    // pose is from pedro (inches, radians, ccw heading)
    public void track(double robotX, double robotY, double headingRad, Alliance alliance) {
        readSensors();
        if (encoder == null || fault != null) {
            aimErrorDeg = 0.0;
            driving = false;
            setPower(0.0);
            return;
        }

        // turret pivot position on the field (not the same as the robot center)
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double pivotX = robotX + TurretConfig.PIVOT_FORWARD_IN * cos - TurretConfig.PIVOT_LEFT_IN * sin;
        double pivotY = robotY + TurretConfig.PIVOT_FORWARD_IN * sin + TurretConfig.PIVOT_LEFT_IN * cos;

        selectHive(pivotX, pivotY, alliance);

        // shooter direction = heading + zero offset - turret angle (turret is cw positive)
        // solve for the turret angle that points at the hive
        double bearingRad = Math.atan2(hiveY - pivotY, hiveX - pivotX);
        double baseDesiredDeg = wrapDeg(Math.toDegrees(
                headingRad + Math.toRadians(TurretConfig.SHOOTER_ZERO_DEG) - bearingRad));

        updateTargetRate(baseDesiredDeg);
        desiredDeg = fitToTravel(baseDesiredDeg + trimDeg);
        aimErrorDeg = desiredDeg - angleDeg;

        boolean pidActive = Math.abs(TurretConfig.PID_P) > 1e-9
                || Math.abs(TurretConfig.PID_I) > 1e-9
                || Math.abs(TurretConfig.PID_D) > 1e-9;
        double power = pidActive ? pidPower(aimErrorDeg) : 0.0;
        if (pidActive && Math.abs(targetRateDegPerSec) > 3.0) { // ignore noise when nothing is moving
            power += targetRateDegPerSec * TurretConfig.AIM_FEEDFORWARD;
        }
        if (pidActive && power != 0.0 && Math.abs(power) < TurretConfig.AIM_MIN_POWER) {
            power = Math.signum(power) * TurretConfig.AIM_MIN_POWER;
        }
        double maxPower = Math.max(0.0, TurretConfig.AIM_MAX_POWER);
        power = Range.clip(power, -maxPower, maxPower);

        power = applyLimits(power); // before the stall check so sitting at a limit isn't a "stall"
        checkStall(power);
        setPower(fault != null ? 0.0 : power);
    }

    // pick the closer hive, only switch if the other one is clearly closer
    private void selectHive(double pivotX, double pivotY, Alliance alliance) {
        double x1, y1, x2, y2;
        if (alliance == Alliance.BLUE) {
            x1 = TurretConfig.BLUE_HIVE_1_X; y1 = TurretConfig.BLUE_HIVE_1_Y;
            x2 = TurretConfig.BLUE_HIVE_2_X; y2 = TurretConfig.BLUE_HIVE_2_Y;
        } else {
            x1 = TurretConfig.RED_HIVE_1_X; y1 = TurretConfig.RED_HIVE_1_Y;
            x2 = TurretConfig.RED_HIVE_2_X; y2 = TurretConfig.RED_HIVE_2_Y;
        }
        double d1 = Math.hypot(pivotX - x1, pivotY - y1);
        double d2 = Math.hypot(pivotX - x2, pivotY - y2);

        if (alliance != trackedAlliance) {
            trackedAlliance = alliance;
            hive = 0;
            haveRate = false;
        }
        if (hive == 0) {
            hive = d1 <= d2 ? 1 : 2;
        } else {
            double current = hive == 1 ? d1 : d2;
            double other = hive == 1 ? d2 : d1;
            if (other + TurretConfig.TARGET_SWITCH_MARGIN_IN < current) {
                hive = hive == 1 ? 2 : 1;
                haveRate = false; // the aim direction jumps, so its speed estimate is meaningless for a moment
            }
        }
        hiveX = hive == 1 ? x1 : x2;
        hiveY = hive == 1 ? y1 : y2;
        hiveDistanceIn = hive == 1 ? d1 : d2;
    }

    // how fast the target angle is changing from the robot moving, smoothed
    private void updateTargetRate(double baseDesiredDeg) {
        double now = nowSec();
        if (!haveRate) {
            targetRateDegPerSec = 0.0;
            haveRate = true;
        } else {
            double dt = now - lastRateSec;
            if (dt > 1e-3) {
                double raw = wrapDeg(baseDesiredDeg - lastBaseDesiredDeg) / dt;
                targetRateDegPerSec += alpha() * (raw - targetRateDegPerSec);
            }
        }
        lastBaseDesiredDeg = baseDesiredDeg;
        lastRateSec = now;
    }

    // angles repeat every 360, so pick the one closest to where the turret is now.
    // with limits on, only pick from the ones inside the limits, and if none fit
    // aim at whichever limit is closest
    private double fitToTravel(double desired) {
        int turns = (int) Math.round((angleDeg - desired) / 360.0);
        double best = desired + 360.0 * turns;
        if (!limitsOn()) return best;

        double min = TurretConfig.MIN_ANGLE_DEG;
        double max = TurretConfig.MAX_ANGLE_DEG;
        boolean found = false;
        for (int k = turns - 2; k <= turns + 2; k++) {
            double candidate = desired + 360.0 * k;
            if (candidate < min || candidate > max) continue;
            if (!found || Math.abs(candidate - angleDeg) < Math.abs(best - angleDeg)) {
                best = candidate;
                found = true;
            }
        }
        return found ? best : Range.clip(best, min, max);
    }

    private boolean limitsOn() {
        return TurretConfig.LIMITS_ENABLED && encoder != null
                && TurretConfig.MIN_ANGLE_DEG < TurretConfig.MAX_ANGLE_DEG;
    }

    // stops any power that would push past a limit. driving back toward center is still allowed
    private double applyLimits(double power) {
        if (!limitsOn()) return power;
        if (power > 0.0 && angleDeg >= TurretConfig.MAX_ANGLE_DEG) return 0.0;
        if (power < 0.0 && angleDeg <= TurretConfig.MIN_ANGLE_DEG) return 0.0;
        return power;
    }

    public boolean atLimit() {
        return limitsOn() && (angleDeg >= TurretConfig.MAX_ANGLE_DEG || angleDeg <= TurretConfig.MIN_ANGLE_DEG);
    }

    // catches a flipped ENCODER_REVERSED or a stuck turret so it doesnt slam into its stop at full power
    private void checkStall(double power) {
        double now = nowSec();
        if (Math.abs(power) < TurretConfig.STALL_POWER) {
            driving = false;
            return;
        }
        double sign = Math.signum(power);
        if (!driving || sign != driveSign) {
            driving = true;
            driveSign = sign;
            driveStartSec = now;
            driveStartDeg = angleDeg;
            return;
        }
        double moved = (angleDeg - driveStartDeg) * sign;
        if (moved >= TurretConfig.STALL_PROGRESS_DEG) {
            driveStartSec = now;
            driveStartDeg = angleDeg;
        } else if (now - driveStartSec > TurretConfig.STALL_SECONDS) {
            fault = moved < -TurretConfig.STALL_PROGRESS_DEG
                    ? "Turret moved the WRONG way. Flip ENCODER_REVERSED."
                    : "Turret is not moving. Check servos, wiring, and the encoder.";
            driving = false;
        }
    }

    // sensors

    private void readSensors() {
        if (encoder == null) return;
        rawTicks = encoder.getCurrentPosition();
        angleDeg = angleFor(rawTicks - encoderZeroTicks);

        double now = nowSec();
        if (haveAngle) {
            double dt = now - lastAngleSec;
            if (dt > 1e-3) speedDegPerSec += alpha() * ((angleDeg - lastAngleDeg) / dt - speedDegPerSec);
        }
        haveAngle = true;
        lastAngleDeg = angleDeg;
        lastAngleSec = now;
    }

    private double angleFor(int ticksFromZero) {
        double perTurretRev = TurretConfig.ENCODER_TICKS_PER_REV * TurretConfig.ENCODER_REVS_PER_TURRET_REV;
        if (perTurretRev == 0.0) return 0.0;
        double ticks = TurretConfig.ENCODER_REVERSED ? -ticksFromZero : ticksFromZero;
        return ticks * 360.0 / perTurretRev;
    }

    // helpers

    // simple pid, error in degrees, output is servo power
    private double pidPower(double errorDeg) {
        double now = nowSec();
        if (Math.abs(errorDeg) <= TurretConfig.AIM_DEADBAND_DEG) {
            pidIntegralDeg = 0.0;
            previousPidErrorDeg = errorDeg;
            filteredDerivativeDegPerSec = 0.0;
            lastPidSec = now;
            return 0.0;
        }

        double dt = lastPidSec == 0.0 ? 0.0 : now - lastPidSec;
        if (dt > 1e-3) {
            pidIntegralDeg += errorDeg * dt;
            double limit = Math.max(0.0, TurretConfig.PID_I_LIMIT_DEG);
            pidIntegralDeg = Range.clip(pidIntegralDeg, -limit, limit);
        }

        double rawDerivative = 0.0;
        if (dt > 1e-3) rawDerivative = (errorDeg - previousPidErrorDeg) / dt;
        double derivativeAlpha = Range.clip(TurretConfig.PID_D_FILTER, 0.01, 1.0);
        filteredDerivativeDegPerSec += derivativeAlpha * (rawDerivative - filteredDerivativeDegPerSec);
        double output = errorDeg * TurretConfig.PID_P
                + pidIntegralDeg * TurretConfig.PID_I
                + filteredDerivativeDegPerSec * TurretConfig.PID_D;

        previousPidErrorDeg = errorDeg;
        lastPidSec = now;
        return output;
    }

    private void setPower(double power) {
        power = applyLimits(power);
        leftPower = power;
        rightPower = TurretConfig.RIGHT_REVERSED ? -power : power;
        if (left != null) left.setPower(leftPower);
        if (right != null) right.setPower(rightPower);
    }

    private static double wrapDeg(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    private static double alpha() {
        return Range.clip(TurretConfig.RATE_FILTER, 0.01, 1.0);
    }

    private static double nowSec() {
        return System.nanoTime() / 1.0e9;
    }

    // accessors

    public void nudgeAimTrimDeg(double deltaDeg) { trimDeg += deltaDeg; }
    public void clearFault() {
        fault = null;
        driving = false;
        pidIntegralDeg = 0.0;
        previousPidErrorDeg = 0.0;
        filteredDerivativeDegPerSec = 0.0;
        lastPidSec = 0.0;
    }

    public boolean canTrack() { return encoder != null; }
    public boolean isAimed() { return hive != 0 && Math.abs(aimErrorDeg) <= TurretConfig.AIM_DEADBAND_DEG; }
    public String getFault() { return fault; }
    public boolean zeroCameFromHandoff() { return zeroFromHandoff; }

    public int getHive() { return hive; }
    public double getHiveDistanceIn() { return hiveDistanceIn; }
    public double getHiveX() { return hiveX; }
    public double getHiveY() { return hiveY; }
    public double getAimTrimDeg() { return trimDeg; }
    public double getDesiredAngleDeg() { return desiredDeg; }
    public double getAimErrorDeg() { return aimErrorDeg; }
    public double getTurretAngleDeg() { return angleDeg; }
    public double getTurretSpeedDegPerSec() { return speedDegPerSec; }
    public double getTargetRateDegPerSec() { return targetRateDegPerSec; }
    public int getEncoderTicks() { return rawTicks; }
    public double getLeftPower() { return leftPower; }
    public double getRightPower() { return rightPower; }

    public void stop() {
        driving = false;
        setPower(0.0);
        if (encoder != null) OpModeStorage.saveTurretZero(encoderZeroTicks); // refreshes the handoff timestamp
    }
}
