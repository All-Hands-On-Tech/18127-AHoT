package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// two flywheel motors on one speed loop. the loop reads one encoder (ENCODER_SOURCE)
// and sends the exact same power to both motors, so they can't fight each other
// or run away if one encoder is unplugged
public class Shooter {
    private final DcMotorEx left;
    private final DcMotorEx right;
    private boolean enabled;

    private double power;
    private double integral;
    private double lastError;
    private final ElapsedTime timer = new ElapsedTime();

    public Shooter(RobotHardware hardware) {
        left = hardware.shooterLeft;
        right = hardware.shooterRight;
    }

    public void setEnabled(boolean enabled) {
        if (enabled && !this.enabled) {
            // fresh start each time it turns on
            integral = 0.0;
            lastError = 0.0;
            timer.reset();
        }
        this.enabled = enabled;
    }

    public void update() {
        RobotHardware.setReversed(left, ShooterConfig.REVERSE_LEFT);
        RobotHardware.setReversed(right, ShooterConfig.REVERSE_RIGHT);

        double dt = timer.seconds();
        timer.reset();

        if (!enabled) {
            power = 0.0;
        } else {
            double target = ShooterConfig.TARGET_RPM;
            double error = target - getMeasuredRpm();

            if (dt > 0.0 && dt < 0.5) {
                integral += error * dt;
                // keep the I term's power within I_LIMIT
                if (ShooterConfig.I > 0.0) {
                    double cap = ShooterConfig.I_LIMIT / ShooterConfig.I;
                    integral = Range.clip(integral, -cap, cap);
                }
            }
            double derivative = (dt > 0.0 && dt < 0.5) ? (error - lastError) / dt : 0.0;
            lastError = error;

            power = ShooterConfig.F * target
                    + ShooterConfig.P * error
                    + ShooterConfig.I * integral
                    + ShooterConfig.D * derivative;
            power = Range.clip(power, 0.0, 1.0); // flywheel only spins forward
        }

        updateBalance(dt);

        // per motor offsets on top of the shared power, only while running.
        // balance trim is split between the two so the average power stays the same
        leftPower = enabled ? Range.clip(power + ShooterConfig.LEFT_OFFSET - balanceTrim / 2.0, 0.0, 1.0) : 0.0;
        rightPower = enabled ? Range.clip(power + ShooterConfig.RIGHT_OFFSET + balanceTrim / 2.0, 0.0, 1.0) : 0.0;
        if (left != null) left.setPower(leftPower);
        if (right != null) right.setPower(rightPower);
    }

    // auto balance: slowly shifts power toward whichever motor is slower until the rpms match.
    // positive trim = right gets more. it's kept between shots so it doesn't relearn every time
    private double balanceTrim;

    private void updateBalance(double dt) {
        if (!ShooterConfig.AUTO_BALANCE || left == null || right == null) {
            balanceTrim = 0.0;
            return;
        }
        if (!enabled || dt <= 0.0 || dt >= 0.5) return;
        double l = Math.abs(getLeftRpm());
        double r = Math.abs(getRightRpm());
        // only learn once both are near speed, spinup is too noisy
        double minRpm = ShooterConfig.TARGET_RPM * ShooterConfig.BALANCE_MIN_FRACTION;
        if (l < minRpm || r < minRpm) return;
        balanceTrim += ShooterConfig.BALANCE_GAIN * (l - r) * dt;
        balanceTrim = Range.clip(balanceTrim, -ShooterConfig.BALANCE_LIMIT, ShooterConfig.BALANCE_LIMIT);
    }

    public double getBalanceTrim() { return balanceTrim; }

    private double leftPower;
    private double rightPower;
    public double getLeftPower() { return leftPower; }
    public double getRightPower() { return rightPower; }

    // speed the loop uses, from the encoder picked in ENCODER_SOURCE.
    // abs() so a backwards-counting encoder doesn't make it run away
    public double getMeasuredRpm() {
        double l = Math.abs(getLeftRpm());
        double r = Math.abs(getRightRpm());
        switch (ShooterConfig.ENCODER_SOURCE) {
            case 1: return right != null ? r : l;
            case 2: return (left != null && right != null) ? (l + r) / 2.0 : (left != null ? l : r);
            default: return left != null ? l : r;
        }
    }

    public double getTargetRpm() { return enabled ? ShooterConfig.TARGET_RPM : 0.0; }
    public double getPower() { return power; }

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
