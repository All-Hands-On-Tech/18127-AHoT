package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Flower ramp on position servos with tunable up/down setpoints. */
public class FlowerMech {
    private final Servo left;
    private final Servo right;

    public FlowerMech(RobotHardware hardware) {
        left = hardware.flowerServoLeft;
        right = hardware.flowerServoRight;
        setUp();
    }

    /** Moves to configured positions; down wins if both are pressed. */
    public void update(boolean rampDown, boolean rampUp) {
        if (rampDown) {
            setDown();
        } else if (rampUp) {
            setUp();
        }
    }

    private void setDown() {
        setPosition(left, RobotConstants.FLOWER_LEFT_DOWN_POSITION);
        setPosition(right, RobotConstants.FLOWER_RIGHT_DOWN_POSITION);
    }

    private void setUp() {
        setPosition(left, RobotConstants.FLOWER_LEFT_UP_POSITION);
        setPosition(right, RobotConstants.FLOWER_RIGHT_UP_POSITION);
    }

    private static void setPosition(Servo servo, double position) {
        if (servo != null) servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public void stop() {
        // Position servos hold last commanded target.
    }
}
