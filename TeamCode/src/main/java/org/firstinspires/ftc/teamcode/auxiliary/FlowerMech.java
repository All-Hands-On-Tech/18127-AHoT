package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.FlowerConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Flower ramp on two position servos with tunable up/down setpoints. */
public class FlowerMech {
    private final Servo left;
    private final Servo right;
    private boolean down;

    public FlowerMech(RobotHardware hardware) {
        left = hardware.flowerServoLeft;
        right = hardware.flowerServoRight;
        apply();
    }

    /** Down wins if both are pressed. */
    public void update(boolean rampDown, boolean rampUp) {
        if (rampDown) {
            down = true;
        } else if (rampUp) {
            down = false;
        }
        apply(); // every loop, so Dashboard position changes show up right away
    }

    private void apply() {
        setPosition(left, down ? FlowerConfig.LEFT_DOWN : FlowerConfig.LEFT_UP);
        setPosition(right, down ? FlowerConfig.RIGHT_DOWN : FlowerConfig.RIGHT_UP);
    }

    private static void setPosition(Servo servo, double position) {
        if (servo != null) servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public boolean isDown() { return down; }

    public void stop() {
        // Position servos hold last commanded target.
    }
}
