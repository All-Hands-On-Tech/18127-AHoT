package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.BlockerConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Blocker on one position servo. Each button press toggles between up and down. */
public class Blocker {
    private final Servo servo;
    private boolean up;
    private boolean wasPressed;

    public Blocker(RobotHardware hardware) {
        servo = hardware.blockerServo;
        up = BlockerConfig.START_UP;
        apply();
    }

    /** Pass the raw button; the toggle only fires on the press, not while it is held. */
    public void update(boolean togglePressed) {
        if (togglePressed && !wasPressed) up = !up;
        wasPressed = togglePressed;
        apply(); // every loop, so Dashboard position changes show up right away
    }

    private void apply() {
        if (servo == null) return;
        double target = up ? BlockerConfig.POSITION_UP : BlockerConfig.POSITION_DOWN;
        servo.setPosition(Range.clip(target, 0.0, 1.0));
    }

    public boolean isUp() { return up; }

    public void stop() {
        // Position servo holds its last target.
    }
}
