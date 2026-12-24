package org.firstinspires.ftc.teamcode.rookie_botmechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class FieldCentricDrive {
    private DcMotor FrontLeftDrive, FrontRightDrive, BackLeftDrive, BackRightDrive;
    private IMU imu;

    // initialization
    public void init(HardwareMap  haMap) {

        FrontLeftDrive = haMap.get(DcMotor.class, "FrontLeftDrive");
        FrontRightDrive = haMap.get(DcMotor.class, "FrontRightDrive");
        BackLeftDrive = haMap.get(DcMotor.class, "BackLeftDrive");
        BackRightDrive = haMap.get(DcMotor.class, "BackRightDrive");

        // mecanum wheel orientation
        FrontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        BackLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        FrontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        BackRightDrive.setDirection(DcMotor.Direction.FORWARD);

        FrontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BackLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FrontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BackRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        imu = haMap.get(IMU.class, "imu");

        // logo facing left and USB facing up on Control Hub
        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);

        imu.initialize(new IMU.Parameters(RevOrientation));
    }

    // forward is y, strafe is rx, rotate is x
    public void drive(double y, double rx, double x) {
        double FrontLeftPower = y+rx+x;
        double BackLeftPower = y-rx+x;
        double FrontRightPower = y-rx-x;
        double BackRightPower = y+rx-x;

        double maxPower = 1.0;
        double maxSpeed = 1.0;

        // ensures that everything is synced in speed and power
        maxPower = Math.max(maxPower, Math.abs(FrontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(BackLeftPower));
        maxPower = Math.max(maxPower, Math.abs(FrontRightPower));
        maxPower = Math.max(maxPower, Math.abs(BackRightPower));

        // sends out robot commands
        FrontLeftDrive.setPower(maxSpeed*(FrontLeftPower/maxPower));
        BackLeftDrive.setPower(maxSpeed*(BackLeftPower/maxPower));
        FrontRightDrive.setPower(maxSpeed*(FrontRightPower/maxPower));
        BackRightDrive.setPower(maxSpeed*(BackRightPower/maxPower));
    }

    public void driveFieldRelative(double y, double rx, double x) {
        double theta = Math.atan2(y, rx);
        double r = Math.hypot(rx, y);

        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        double newy = r * Math.sin(theta);
        double newrx = r * Math.cos(theta);

        this.drive(newy, newrx, x);
    }
}