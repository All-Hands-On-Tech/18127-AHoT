package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.Intake;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.Turret;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public class RRR_Main extends OpMode {
    double y, rx, x;
    boolean intakeRunning = false;
    boolean outtakeRunning = false;
    FieldCentricDrive drive = new FieldCentricDrive();
    Intake newintake = new Intake();
    Intake newouttake = new Intake();
    //private AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    /*private Turret turret = new Turret();

    // to auto update P and D

    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001};
    int stepIndex = 2;*/


    @Override
    public void init() {
        // initialization
        drive.init(hardwareMap);
        newintake.init(hardwareMap);
        newouttake.init(hardwareMap);
        //aprilTagWebcam.init(HardwareMap, telemetry);
        //turret.init(hardwareMap);

        telemetry.addLine("Initialized all mechanisms");
    }

    public void start() {
        //turret.resetTimer();
    }
    @Override
    public void loop() {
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
        //aprilTagWebcam.update();
       // AprilTagDetection id20 = aprilTagWebcam.getTagBySpecificID(20);

        //turret.update(id20);
/*
        if (gamepad2.bWasPressed()) {
            stepIndex = (stepIndex+1) % stepSizes.length;
        }
        if (gamepad2.dpadLeftWasPressed()) {
            turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        }
        if (gamepad2.dpadRightWasPressed()) {
            turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        }
        if (gamepad2.dpadUpWasPressed()) {
            turret.setkD(turret.getkD() + stepSizes[stepIndex]);
        }
        if (gamepad2.dpadDownWasPressed()) {
            turret.setkD(turret.getkD() - stepSizes[stepIndex]);
        }
        if (id20 != null) {
            telemetry.addData("cur ID", aprilTagWebcam);
        } else {
            telemetry.addLine("No april tag detected. Stopping Turret Servos");
        }
        telemetry.addLine("----------------------");
        telemetry.addData("Tuning P", "%.5f (D-pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (B Button)", stepSizes[stepIndex]);*/
    }
}
