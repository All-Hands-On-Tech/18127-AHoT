package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Two flywheel motors with live-tunable closed-loop velocity control. */
public class Shooter {
    private final DcMotorEx left;
    private final DcMotorEx right;
    private boolean enabled;

    public Shooter(RobotHardware hardware) {
        left = hardware.shooterLeft;
        right = hardware.shooterRight;
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public void update() {
        RobotHardware.setReversed(left, ShooterConfig.REVERSE_LEFT);
        RobotHardware.setReversed(right, ShooterConfig.REVERSE_RIGHT);

        double ticksPerSec = ShooterConfig.TARGET_RPM * ShooterConfig.ENCODER_TICKS_PER_REV / 60.0;
        PIDFCoefficients pidf = new PIDFCoefficients(
                ShooterConfig.VELOCITY_P,
                ShooterConfig.VELOCITY_I,
                ShooterConfig.VELOCITY_D,
                ShooterConfig.VELOCITY_F);
        if (left != null) {
            left.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            left.setVelocity(enabled ? ticksPerSec : 0.0);
        }
        if (right != null) {
            right.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            right.setVelocity(enabled ? ticksPerSec : 0.0);
        }
    }

    public double getTargetRpm() { return enabled ? ShooterConfig.TARGET_RPM : 0.0; }

    public double getLeftRpm() {
        return left == null ? 0.0 : left.getVelocity() * 60.0 / ShooterConfig.ENCODER_TICKS_PER_REV;
    }

    public double getRightRpm() {
        return right == null ? 0.0 : right.getVelocity() * 60.0 / ShooterConfig.ENCODER_TICKS_PER_REV;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void stop() {
        enabled = false;
        update();
    }
}
