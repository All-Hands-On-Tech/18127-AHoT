package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Blocker on position servos with tunable open/closed setpoints. */
public class Blocker {
    private final Servo left;
    private final Servo right;

    public Blocker(RobotHardware hardware) {
        left = hardware.blockerServoLeft;
        right = hardware.blockerServoRight;
        setClosed();
    }

    /** Closed wins if both are pressed. */
    public void update(boolean open, boolean closed) {
        if (closed) {
            setClosed();
        } else if (open) {
            setOpen();
        }
    }

    private void setOpen() {
        setPosition(left, RobotConstants.BLOCKER_LEFT_OPEN_POSITION);
        setPosition(right, RobotConstants.BLOCKER_RIGHT_OPEN_POSITION);
    }

    private void setClosed() {
        setPosition(left, RobotConstants.BLOCKER_LEFT_CLOSED_POSITION);
        setPosition(right, RobotConstants.BLOCKER_RIGHT_CLOSED_POSITION);
    }

    private static void setPosition(Servo servo, double position) {
        if (servo != null) servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public void stop() {
        // Position servos hold last commanded target.
    }
}
