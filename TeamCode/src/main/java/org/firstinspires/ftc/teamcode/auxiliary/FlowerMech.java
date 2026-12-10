package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.FlowerConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// flower on two servos, down while the button is held, up when released
public class FlowerMech {
    private final Servo left;
    private final Servo right;
    private boolean down;

    public FlowerMech(RobotHardware hardware) {
        left = hardware.flowerServoLeft;
        right = hardware.flowerServoRight;
        apply();
    }

    // call every loop with the button
    public void setDown(boolean down) {
        this.down = down;
        apply();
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
        setDown(false);
    }
}
