package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Two intake motors that can each be run on their own. */
public class Intake {
    private final DcMotorEx first;
    private final DcMotorEx second;

    public Intake(RobotHardware hardware) {
        first = hardware.intakePrimary;
        second = hardware.intakeSecondary;
    }

    public void update(boolean runFirst, boolean runSecond) {
        run(first, runFirst);
        run(second, runSecond);
    }

    private static void run(DcMotorEx motor, boolean on) {
        if (motor != null) motor.setPower(on ? RobotConstants.INTAKE_POWER : 0.0);
    }

    public void stop() {
        update(false, false);
    }
}
