package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Two intake motors driven together for intake/transfer. */
public class Intake {
    private final DcMotorEx first;
    private final DcMotorEx second;

    public Intake(RobotHardware hardware) {
        first = hardware.intakePrimary;
        second = hardware.intakeSecondary;
    }

    /** Power in range [-1, 1], positive pulls game elements in. */
    public void update(double power) {
        run(first, power);
        run(second, power);
    }

    private static void run(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(Range.clip(power, -1.0, 1.0) * RobotConstants.INTAKE_POWER);
    }

    public void stop() {
        update(0.0);
    }
}
