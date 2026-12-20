package org.firstinspires.ftc.teamcode.auto.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.auto.paths.DownPaths;

@Autonomous(name = "Red Down", group = "Auto")
public class RedDownAuto extends AutoBase {
    private final DownPaths paths = new DownPaths();

    @Override
    protected Object paths() { return paths; }

    @Override
    protected void runAuto() {
        drive(paths.path1());
        shoot(1.0, 1.5);

        intakeIn();
        drive(paths.path2());

        intakeOff();
        drive(paths.path3());
        shoot(1.0, 1.5);

        drive(paths.path4());
    }
}
