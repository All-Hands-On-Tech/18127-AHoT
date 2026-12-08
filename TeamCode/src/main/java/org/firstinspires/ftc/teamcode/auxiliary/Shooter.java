package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Two shooter motors driven with the same power. A PIDF loop holds the target
 * velocity, and a bang-bang override gives full power after a large speed drop.
 */
public class Shooter {
    private final DcMotorEx primary;
    private final DcMotorEx secondary;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean enabled;
    private double integral;
    private double lastError;
    private double velocity;
    private double power;

    public Shooter(RobotHardware hardware) {
        primary = hardware.shooterLeft;
        secondary = hardware.shooterRight;
    }

    public void toggle() {
        setEnabled(!enabled);
    }

    public void setEnabled(boolean enabled) {
        if (this.enabled == enabled) return;
        this.enabled = enabled;
        integral = 0.0;
        lastError = RobotConstants.SHOOTER_TARGET_VELOCITY;
        timer.reset();
    }

    public void update() {
        if (!enabled) {
            velocity = primary != null ? Math.abs(primary.getVelocity()) : 0.0;
            applyPower(0.0);
            return;
        }

        double target = RobotConstants.SHOOTER_TARGET_VELOCITY;
        velocity = primary != null ? Math.abs(primary.getVelocity()) : 0.0;
        double error = target - velocity;

        double dt = Math.max(timer.seconds(), 1e-3);
        timer.reset();

        double output;
        if (error > RobotConstants.SHOOTER_BANG_THRESHOLD) {
            output = RobotConstants.SHOOTER_MAX_POWER;
            integral = 0.0;
        } else {
            if (RobotConstants.SHOOTER_I != 0.0) {
                double limit = RobotConstants.SHOOTER_I_LIMIT / RobotConstants.SHOOTER_I;
                integral = Range.clip(integral + error * dt, -limit, limit);
            }
            double derivative = (error - lastError) / dt;
            output = RobotConstants.SHOOTER_P * error
                    + RobotConstants.SHOOTER_I * integral
                    + RobotConstants.SHOOTER_D * derivative
                    + RobotConstants.SHOOTER_F * target;
        }
        lastError = error;

        applyPower(Range.clip(output, 0.0, RobotConstants.SHOOTER_MAX_POWER));
    }

    private void applyPower(double value) {
        power = value;
        if (primary != null) primary.setPower(value);
        if (secondary != null) secondary.setPower(value);
    }

    public void stop() {
        enabled = false;
        applyPower(0.0);
    }

    public boolean isEnabled() { return enabled; }
    public double getVelocity() { return velocity; }
    public double getPower() { return power; }
}
