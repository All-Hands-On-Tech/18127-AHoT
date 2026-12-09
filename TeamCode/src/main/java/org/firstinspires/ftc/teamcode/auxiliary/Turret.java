package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Two continuous servos. D-pad left or right turns them; let go and they stop. */
public class Turret {
    private final CRServo left;
    private final CRServo right;
    private double leftPower;
    private double rightPower;

    public Turret(RobotHardware hardware) {
        left = hardware.turretServoLeft;
        right = hardware.turretServoRight;
    }

    public void update(boolean dpadLeft, boolean dpadRight) {
        double power = 0.0;
        if (dpadLeft && !dpadRight) power = -TurretConfig.POWER;
        if (dpadRight && !dpadLeft) power = TurretConfig.POWER;

        leftPower = power;
        rightPower = TurretConfig.RIGHT_REVERSED ? -power : power;
        if (left != null) left.setPower(leftPower);
        if (right != null) right.setPower(rightPower);
    }

    public double getLeftPower() { return leftPower; }
    public double getRightPower() { return rightPower; }

    public void stop() {
        update(false, false);
    }
}
