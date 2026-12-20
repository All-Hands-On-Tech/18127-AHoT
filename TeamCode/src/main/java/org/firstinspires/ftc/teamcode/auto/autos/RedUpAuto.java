package org.firstinspires.ftc.teamcode.auto.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.auto.paths.UpPaths;

@Autonomous(name = "Red Up", group = "Auto")
public class RedUpAuto extends AutoBase {
    private final UpPaths paths = new UpPaths();

    @Override
    protected Object paths() { return paths; }

    @Override
    protected void runAuto() {
        // hop to the shooting spot and shoot the preloads
        drive(paths.path1());
        shoot(1.0, 1.5);

        // drive to the pickup with the intake already running
        intakeOff();
        drive(paths.path2(), 0.7);

        // flower down and push in slowly to grab the balls
        flowerDown();
        drive(paths.path3(), 0.3);
        intakeIn();
        waitSeconds(3.0); // give the intake a moment to pull the last ball in

        // head back to the shooting spot, flower up on the way.
        // keep the intake running a bit so balls settle, then stop it
        startDrive(paths.path4());
        flowerUp();
        waitSeconds(0.5);
        intakeOff();
        waitForDrive();

        // shoot what we picked up
        shoot(1.0, 1.5);

        // park in the red box
        drive(paths.path5());
    }
}
