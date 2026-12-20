package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.FlowerConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// flower on two servos. setDown() picks the target, the positions come from FlowerConfig.
// call setDown() every loop so the smoothing keeps moving it
public class FlowerMech {
    private final Servo left;
    private final Servo right;
    private boolean down;

    // where we're currently telling each servo to be
    private double leftCmd = FlowerConfig.LEFT_UP;
    private double rightCmd = FlowerConfig.RIGHT_UP;
    private final ElapsedTime timer = new ElapsedTime();

    public FlowerMech(RobotHardware hardware) {
        left = hardware.flowerServoLeft;
        right = hardware.flowerServoRight;
        setPosition(left, leftCmd);
        setPosition(right, rightCmd);
        timer.reset();
    }

    public void setDown(boolean down) {
        this.down = down;
        double dt = Math.min(timer.seconds(), 0.1); // cap dt so a long pause doesn't make it jump
        timer.reset();

        double leftTarget = down ? FlowerConfig.LEFT_DOWN : FlowerConfig.LEFT_UP;
        double rightTarget = down ? FlowerConfig.RIGHT_DOWN : FlowerConfig.RIGHT_UP;

        if (FlowerConfig.SMOOTHING) {
            leftCmd = step(leftCmd, leftTarget, dt);
            rightCmd = step(rightCmd, rightTarget, dt);
        } else {
            leftCmd = leftTarget;
            rightCmd = rightTarget;
        }
        setPosition(left, leftCmd);
        setPosition(right, rightCmd);
    }

    // P control on the commanded position: speed = KP * error, clamped between MIN and MAX speed
    private static double step(double current, double target, double dt) {
        double error = target - current;
        if (Math.abs(error) <= FlowerConfig.TOLERANCE) return target;
        double speed = Range.clip(FlowerConfig.KP * Math.abs(error), FlowerConfig.MIN_SPEED, FlowerConfig.MAX_SPEED);
        double move = Math.min(speed * dt, Math.abs(error)); // never go past the target
        return current + Math.signum(error) * move;
    }

    private static void setPosition(Servo servo, double position) {
        if (servo != null) servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public boolean isDown() { return down; }
    public double getLeftCommand() { return leftCmd; }
    public double getRightCommand() { return rightCmd; }

    // opmode is ending so there are no more loops to smooth in, just send it up
    public void stop() {
        down = false;
        leftCmd = FlowerConfig.LEFT_UP;
        rightCmd = FlowerConfig.RIGHT_UP;
        setPosition(left, leftCmd);
        setPosition(right, rightCmd);
    }
}
