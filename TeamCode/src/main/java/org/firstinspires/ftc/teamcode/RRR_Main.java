package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import rookie_botmechanisms.Auxiliaries;
import rookie_botmechanisms.FieldCentricDrive;

public class RRR_Main extends OpMode {

    FieldCentricDrive drive = new FieldCentricDrive();
    Auxiliaries intake = new Auxiliaries();
    double y, rx, x;
    @Override
    public void init() {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
    }


    @Override
    public void loop() {
        y = gamepad1.left_stick_y;
        rx = gamepad1.left_stick_x;
        x = gamepad1.right_stick_x;

        drive.driveFieldRelative(y, rx, x);

        if (gamepad1.rightBumperWasPressed())
        {
            Auxiliaries.intake();
        }
    }
}
