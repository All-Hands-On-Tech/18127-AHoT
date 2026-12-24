package org.firstinspires.ftc.teamcode.rookie_botmechanisms;

import static java.lang.Thread.sleep;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class FlowerMech {
    private CRServo FlowerRight, FlowerLeft;

    public void init(HardwareMap haMap) {
        FlowerRight = haMap.get(CRServo.class, "FlowerRight");
        FlowerLeft = haMap.get(CRServo.class, "FlowerLeft");

        FlowerRight.setDirection(CRServo.Direction.FORWARD);
        FlowerLeft.setDirection(CRServo.Direction.REVERSE);

        FlowerRight.setPower(0.0);
        FlowerLeft.setPower(0.0);
    }

    ElapsedTime flowertimer = new ElapsedTime();
    public void FlowerDown() {
        flowertimer.reset();
        FlowerRight.setPower(1.0);
        FlowerLeft.setPower(1.0);
        if (flowertimer.seconds() >= 1) {
            FlowerRight.setPower(0.0);
            FlowerLeft.setPower(0.0);
        }
    }
    public void FlowerUp() {
        flowertimer.reset();
        FlowerRight.setPower(-1.0);
        FlowerLeft.setPower(-1.0);
        if (flowertimer.seconds() >= 1) {
            FlowerRight.setPower(0.0);
            FlowerLeft.setPower(0.0);
        }
    }
}
