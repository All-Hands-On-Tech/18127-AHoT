package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Flower ramp on two continuous servos that always spin in opposite directions. */
public class FlowerMech {
    private final CRServo first;
    private final CRServo second;

    public FlowerMech(RobotHardware hardware) {
        first = hardware.flowerServoLeft;
        second = hardware.flowerServoRight;
    }

    /** Moves only while a button is held; down wins if both are pressed. */
    public void update(boolean rampDown, boolean rampUp) {
        double power = rampDown ? RobotConstants.FLOWER_POWER
                : rampUp ? -RobotConstants.FLOWER_POWER
                : 0.0;
        if (first != null) first.setPower(power);
        if (second != null) second.setPower(-power);
    }

    public void stop() {
        update(false, false);
    }
}
