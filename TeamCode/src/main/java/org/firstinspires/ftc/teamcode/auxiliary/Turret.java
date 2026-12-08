package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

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

    public Turret(RobotHardware hardware) {
        first = hardware.turretServoLeft;
        second = hardware.turretServoRight;
        encoder = hardware.turretEncoder;
    }

    /** Manual turret control. Left and right commands are mutually exclusive. */
    public void updateManual(boolean left, boolean right) {
        double base = RobotConstants.TURRET_MANUAL_POWER * RobotConstants.TURRET_POWER_SIGN;
        double power = left ? -base : right ? base : 0.0;
        setPower(power);
    }

    public double getAngle() {
        if (encoder == null) return 0.0;
        double ticks = encoder.getCurrentPosition();
        if (RobotConstants.TURRET_ENCODER_REVERSED) ticks = -ticks;
        return ticks / RobotConstants.TURRET_TICKS_PER_REV * 2.0 * Math.PI;
    }

    private void setPower(double power) {
        if (first != null) first.setPower(power);
        if (second != null) second.setPower(-power);
    }

    public void stop() {
        setPower(0.0);
    }
}
