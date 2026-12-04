package org.firstinspires.ftc.teamcode.auxiliary;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Free-spinning turret on two continuous servos that turn in opposite directions.
 * Angles are radians, zero is robot-forward, positive is counter-clockwise.
 */
public class Turret {
    private final CRServo first;
    private final CRServo second;
    private final DcMotorEx encoder;

    private double error;

    public Turret(RobotHardware hardware) {
        first = hardware.turretServoLeft;
        second = hardware.turretServoRight;
        encoder = hardware.turretEncoder;
    }

    /** Points the turret at the configured field target from the current robot pose. */
    public void update(Pose robot) {
        if (encoder == null) {
            setPower(0.0);
            return;
        }

        double toTarget = Math.atan2(RobotConstants.TURRET_TARGET_Y - robot.y(),
                RobotConstants.TURRET_TARGET_X - robot.x());
        double desired = toTarget - robot.heading()
                + Math.toRadians(RobotConstants.TURRET_AIM_OFFSET_DEG);
        error = Angle.normalizeSigned(desired - getAngle());

        if (Math.abs(error) < Math.toRadians(RobotConstants.TURRET_DEADBAND_DEG)) {
            setPower(0.0);
            return;
        }
        double power = Range.clip(RobotConstants.TURRET_P * error,
                -RobotConstants.TURRET_MAX_POWER, RobotConstants.TURRET_MAX_POWER);
        setPower(power * RobotConstants.TURRET_POWER_SIGN);
    }

    public double getAngle() {
        if (encoder == null) return 0.0;
        double ticks = encoder.getCurrentPosition();
        if (RobotConstants.TURRET_ENCODER_REVERSED) ticks = -ticks;
        return ticks / RobotConstants.TURRET_TICKS_PER_REV * 2.0 * Math.PI;
    }

    public double getError() { return error; }

    private void setPower(double power) {
        if (first != null) first.setPower(power);
        if (second != null) second.setPower(-power);
    }

    public void stop() {
        setPower(0.0);
    }
}
