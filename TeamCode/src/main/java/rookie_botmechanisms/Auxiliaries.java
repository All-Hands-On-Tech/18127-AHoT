package rookie_botmechanisms;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Auxiliaries {

    private DcMotor IntakeMotorLeft, IntakeMotorRight;
    private CRServo FlowerRight, FlowerLeft;

    // initialization
    public void init(HardwareMap haMap) {
        IntakeMotorLeft = haMap.get(DcMotor.class, "IntakeMotorLeft");
        IntakeMotorRight = haMap.get(DcMotor.class, "IntakeMotorRight");
        FlowerRight = haMap.get(CRServo.class, "FlowerRight");
        FlowerLeft = haMap.get(CRServo.class, "FlowerLeft");

        IntakeMotorRight.setDirection(DcMotor.Direction.FORWARD);
        IntakeMotorLeft.setDirection(DcMotor.Direction.REVERSE);

        IntakeMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        IntakeMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        FlowerRight.setPower(0);
        FlowerLeft.setPower(0);

        IntakeMotorRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        IntakeMotorLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void intake() {
        double IntakeSpeed = 1.0;

        IntakeMotorLeft.setPower(IntakeSpeed);
        IntakeMotorRight.setPower(IntakeSpeed);
    }

    public void outake() {
        double IntakeSpeed = -1.0;

        IntakeMotorLeft.setPower(IntakeSpeed);
        IntakeMotorRight.setPower(IntakeSpeed);
    }
}
