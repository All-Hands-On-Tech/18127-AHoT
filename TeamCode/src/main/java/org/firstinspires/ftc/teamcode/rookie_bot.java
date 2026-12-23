package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp (name = "rookie_bot Robot-centric", group = "Teleop")
public class rookie_bot extends LinearOpMode {
    private DcMotor LeftBackDrive;
    private DcMotor RightBackDrive;
    private DcMotor LeftFrontDrive;
    private DcMotor RightFrontDrive;
    private CRServo LeftFlower;
    private CRServo RightFlower;

    public void runOpMode() {
        LeftBackDrive = hardwareMap.get(DcMotor.class, "LeftBackDrive");
        RightBackDrive = hardwareMap.get(DcMotor.class, "RightBackDrive");
        LeftFrontDrive = hardwareMap.get(DcMotor.class, "LeftFrontDrive");
        RightFrontDrive = hardwareMap.get(DcMotor.class, "RightFrontDrive");
        LeftFlower = hardwareMap.get(CRServo.class, "LeftFlower");
        RightFlower = hardwareMap.get(CRServo.class, "RightFlower");

        // direction for each motor
        LeftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        RightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        LeftFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        RightFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        // zero power behavior
        LeftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LeftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        RightFlower.setPower(0);
        LeftFlower.setPower(0);

        while(opModeIsActive()) {
            double y = gamepad1.left_stick_y;
            double rx = -gamepad1.right_stick_x;
            double x = -gamepad1.left_stick_x;

            //mecanum drive power specifications
            double LeftFrontPower = y+x+rx;
            double RightFrontPower = y-x-rx;
            double LeftBackPower = y-x+rx;
            double RightBackPower = y+x-rx;

            // deadzone
            if ((LeftFrontPower < 0.05) && (LeftFrontPower > -0.05))
            {
                LeftFrontPower = 0;
            }
            if ((RightFrontPower < 0.05) && (RightFrontPower > -0.05))
            {
                RightFrontPower = 0;
            }
            if ((LeftBackPower < 0.05) && (LeftBackPower > -0.05))
            {
                LeftBackPower = 0;
            }
            if ((RightBackPower < 0.05) && (RightBackPower > -0.05))
            {
                RightBackPower = 0;
            }

            // setting power
            LeftFrontDrive.setPower(LeftFrontPower);
            RightFrontDrive.setPower(RightFrontPower);
            LeftBackDrive.setPower(LeftBackPower);
            RightBackDrive.setPower(RightBackPower);

            if (gamepad2.right_bumper)
            {
                LeftFlower.setPower(1.0);
                RightFlower.setPower(1.0);
                // wait one second
                sleep(100);
                LeftFlower.setPower(0.0);
                RightFlower.setPower(0.0);
            }
            else if (gamepad2.left_bumper)
            {
                LeftFlower.setPower(-1.0);
                RightFlower.setPower(-1.0);
                // wait one second
                sleep(100);
                LeftFlower.setPower(0.0);
                RightFlower.setPower(0.0);
            }
            else
            {
                LeftFlower.setPower(0);
                RightFlower.setPower(0);
            }

            telemetry.addData("Left Front Power", LeftFrontDrive.getPower());
            telemetry.addData("Right Front Power", RightFrontDrive.getPower());
            telemetry.addData("Left Back Power", LeftBackDrive.getPower());
            telemetry.addData("Right Back Power", RightBackDrive.getPower());

            telemetry.addData("Gamepad1 y value", gamepad1.left_stick_y);
            telemetry.addData("Gamepad1 x value", gamepad1.left_stick_x);
            telemetry.addData("Gamepad1 rx value", gamepad1.right_stick_x);
            telemetry.update();


        }


    }
}
