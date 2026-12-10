package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.BlockerConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// blocker servo, open while the button is held, closed when released
public class Blocker {
    private final Servo servo;
    private boolean open;

    public Blocker(RobotHardware hardware) {
        servo = hardware.blockerServo;
        apply();
    }

    // call every loop with the button
    public void setOpen(boolean open) {
        this.open = open;
        apply();
    }

    private void apply() {
        if (servo == null) return;
        double target = open ? BlockerConfig.POSITION_OPEN : BlockerConfig.POSITION_CLOSED;
        servo.setPosition(Range.clip(target, 0.0, 1.0));
    }

    public boolean isOpen() { return open; }

    public void stop() {
        setOpen(false);
    }
}
