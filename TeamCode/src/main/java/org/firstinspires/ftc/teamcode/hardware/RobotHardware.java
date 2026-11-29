package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/** New robot mechanism hardware. Add/remove devices as the final robot is configured. */
public class RobotHardware {
    public final DcMotorEx intakeMotor;
    public final DcMotorEx auxiliaryMotor;
    public final Servo auxiliaryServo;
    public final CRServo continuousServo;

    public RobotHardware(HardwareMap map) {
        intakeMotor = map.tryGet(DcMotorEx.class, RobotConstants.INTAKE_MOTOR);
        auxiliaryMotor = map.tryGet(DcMotorEx.class, RobotConstants.AUXILIARY_MOTOR);
        auxiliaryServo = map.tryGet(Servo.class, RobotConstants.AUXILIARY_SERVO);
        continuousServo = null;
    }

    public void stopMechanisms() {
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        if (auxiliaryMotor != null) auxiliaryMotor.setPower(0.0);
    }
}