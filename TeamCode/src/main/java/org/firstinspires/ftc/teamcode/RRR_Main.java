package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.rookie_botmechanisms.FlowerMech;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.Intake;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.rookie_botmechanisms.Turret;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public class RRR_Main extends OpMode {
    double y, rx, x;
    boolean intakeRunning = false;
    boolean outtakeRunning = false;
    FieldCentricDrive drive = new FieldCentricDrive();
    Intake intake = new Intake();

    FlowerMech flowerMech = new FlowerMech();
    //private AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    /*private Turret turret = new Turret();

    // to auto update P and D

    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001};
    int stepIndex = 2;*/


    @Override
    public void init() {
        // initialization
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        flowerMech.init(hardwareMap);
        //aprilTagWebcam.init(HardwareMap, telemetry);
        //turret.init(hardwareMap);

        telemetry.addLine("Initialized all mechanisms");
    }

    public void start() {
        //turret.resetTimer();
        telemetry.speak("Hello.");
    }

    int speakingcount = 0;
    @Override
    public void loop() {
        if (speakingcount == 0) {
            telemetry.speak("I will be your robot today.");
            speakingcount++;
        }
        y = gamepad1.left_stick_y;
        rx = gamepad1.left_stick_x;
        x = gamepad1.right_stick_x;


        // control hub speaking
        boolean wasYPressed = false;

        boolean isYPressed = gamepad1.y;

        if (isYPressed && !wasYPressed) {
            telemetry.speak("I recently invented a new surgery robot.\n" +
                    "-Currently it only operates on batteries\n" +
                    "Why did the FLL team need a boat?\n" +
                    "-To test their row-bot\n" +
                    "Why don’t robots have any brothers?\n" +
                    "-They only have trans-sisters\n" +
                    "What’s a robots favorite music genre\n" +
                    "-Heavy metal\n" +
                    "Why did the robot go to the shoe store\n" +
                    "-to get rebooted\n" +
                    "What’s a robots favorite animal?\n" +
                    "-A cow-culator\n" +
                    "Why do robots like pancakes?\n" +
                    "-They are batter-y\n" +
                    "What’s a robots favorite snack?\n" +
                    "-Micro-chips\n" +
                    "Why did the robot sneeze?\n" +
                    "-It had a computer virus\n" +
                    "Why don’t robots get scared?\n" +
                    "-They have nerves of steel\n" +
                    "Why was the robot tired when it got out of the car?\n" +
                    "-It had a hard drive\n" +
                    "Why did the robot have to practice?\n" +
                    "-It was a bit rusty\n" +
                    "Why was the robot dog itchy?\n" +
                    "-It had roboticks\n" +
                    "Why do you call a robot that drives a car?\n" +
                    "-A road-bot\n" +
                    "Where does the robot go for vacation?\n" +
                    "-Wireland\n" +
                    "-Bots-wanna\n" +
                    "Why was the robot mechanic never lonely?\n" +
                    "-He could always make new friends\n" +
                    "What do you call a frozen robot?\n" +
                    "-An ice-borg\n" +
                    "A robot was accused of stealing power for his batteries, do you wanna know his response?\n" +
                    "    guilty as charged\n" +
                    "What is a robots favorite dessert\n" +
                    "    raspberry pi\n" +
                    "Why did the robot get angry?\n" +
                    "    everyone kept pushing its buttons\n" +
                    "People are always shocked when they find out I don’t know how to wire a robot.\n" +
                    "How do you know when a robot is out of batteries?\n" +
                    "-it losses its spark\n" +
                    "I’m trying to to think of a good wiring joke, but I keep coming up short\n" +
                    "Do you know why the robot is veering left?\n" +
                    "    someone didn’t program it right\n" +
                    "Why did the robot steal a power cord?\n" +
                    "    it was re-volting\n" +
                    "What did the robotic frog say?\n" +
                    "    rivet rivet\n" +
                    "How do you control a robotic pirate?\n" +
                    "    Arggg-taficial intelligence\n" +
                    "What do you call a bored robot?\n" +
                    "    A sigh borg\n" +
                    "What do you call an invisible robot?\n" +
                    "    C-through P0\n" +
                    "Why did the programmer steal my keyboard?\n" +
                    "    They wanted to take Ctrl\n" +
                    "Did you hear about my robot that can turn in a tractor?\n" +
                    "    it’s a trans-farmer\n" +
                    "Why did the cat attack the computer?\n" +
                    "    it was going after the mouse");
        }
        wasYPressed = isYPressed;




        drive.driveFieldRelative(y, rx, x);

        // intake
        boolean intake_on = false;
        boolean outtake_on = false;
        if (gamepad1.rightBumperWasPressed() && (intake_on == false)) {
            intake.intake();
            telemetry.speak("Intake on.");
            telemetry.addLine("Intake on.");
            intake_on = true;
            if (outtake_on == true) {
                outtake_on = false;
            }
        }
        else if (gamepad1.rightBumperWasPressed() && (intake_on == true)) {
            intake.stop();
            telemetry.speak("Intake off.");
            telemetry.addLine("Intake off.");
            intake_on = false;
        }
        if (gamepad1.leftBumperWasPressed() && (outtake_on == false)) {
            intake.outtake();
            telemetry.speak("Out-take on.");
            telemetry.addLine("Outtake on.");
            if (intake_on == true)
            {
                intake_on = false;
            }
            outtake_on = true;
        }
        else if (gamepad1.leftBumperWasPressed() && (outtake_on == true)) {
            intake.stop();
            telemetry.speak("Out-take off.");
            telemetry.addLine("Outtake off");
            outtake_on = false;
        }

        // flower mech

        boolean flowerdown = false;
        if (gamepad2.rightBumperWasPressed() && (flowerdown == false))
        {
            flowerMech.FlowerDown();
            flowerdown = true;
        }
        else if (gamepad2.rightBumperWasPressed() && (flowerdown == true))
        {
            flowerMech.FlowerUp();
            flowerdown = false;
        }
        else {
            telemetry.addLine("Flower Mech's messed up. IF ALL ELSE FAILS, if it's stuck down, smash it off or just play defense.");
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
