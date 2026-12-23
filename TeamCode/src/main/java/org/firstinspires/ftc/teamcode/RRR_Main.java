package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.Intake;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.FieldCentricDrive;
@TeleOp(name = "RRR Main")
public class RRR_Main extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Initialization
        FieldCentricDrive drive = new FieldCentricDrive();
        Intake newintake = new Intake();
        Intake newouttake = new Intake();
        double y, rx, x;
        boolean intakeRunning = false;
        boolean outtakeRunning = false;

        // initialization
        drive.init(hardwareMap);
        newintake.init(hardwareMap);
        newouttake.init(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            y = gamepad1.left_stick_y;
            rx = gamepad1.left_stick_x;
            x = gamepad1.right_stick_x;

            drive.driveFieldRelative(y, rx, x);

            if (gamepad1.rightBumperWasPressed()) {
                intakeRunning = !intakeRunning;
            }

            if (intakeRunning) {
                newintake.intake(); // Calls the function from Intake.java
            }
            else
            {
                newintake.stop();
            }

            if (gamepad1.leftBumperWasPressed()) {
                outtakeRunning = !outtakeRunning;
            }
            if (outtakeRunning) {
                newouttake.intake();
            }
            else {
                newouttake.stop();
            }
        }
    }
}