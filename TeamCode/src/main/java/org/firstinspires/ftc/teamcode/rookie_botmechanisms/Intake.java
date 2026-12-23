package org.firstinspires.ftc.teamcode.rookie_botmechanisms;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    private DcMotor IntakeMotorLeft, IntakeMotorRight;
    private CRServo FlowerRight, FlowerLeft;

    // initialization
    public void init(HardwareMap haMap) {
        IntakeMotorLeft = haMap.get(DcMotor.class, "IntakeMotorLeft");
        IntakeMotorRight = haMap.get(DcMotor.class, "IntakeMotorRight");

        IntakeMotorRight.setDirection(DcMotor.Direction.FORWARD);
        IntakeMotorLeft.setDirection(DcMotor.Direction.REVERSE);

        IntakeMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        IntakeMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        IntakeMotorRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        IntakeMotorLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    double IntakeSpeed;
    public void intake() {
        IntakeSpeed = 1.0;

        IntakeMotorLeft.setPower(IntakeSpeed);
        IntakeMotorRight.setPower(IntakeSpeed);
    }

    public void outtake() {
        IntakeSpeed = -1.0;

        IntakeMotorLeft.setPower(IntakeSpeed);
        IntakeMotorRight.setPower(IntakeSpeed);
    }

    public void stop() {
        IntakeSpeed = 0.0;

        IntakeMotorLeft.setPower(IntakeSpeed);
        IntakeMotorRight.setPower(IntakeSpeed);
    }
}
