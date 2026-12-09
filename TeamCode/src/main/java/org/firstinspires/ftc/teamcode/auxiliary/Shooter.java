package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Two shooter motors: full power while enabled, off otherwise. */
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
        double power = enabled ? ShooterConfig.POWER : 0.0;
        RobotHardware.setReversed(left, ShooterConfig.REVERSE_LEFT);
        RobotHardware.setReversed(right, ShooterConfig.REVERSE_RIGHT);
        if (left != null) left.setPower(power);
        if (right != null) right.setPower(power);
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void stop() {
        enabled = false;
        update();
    }
}
