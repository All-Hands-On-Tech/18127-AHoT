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
        drive(paths.path1());
        shoot(1.0, 1.5);

        intakeIn();
        drive(paths.path2());
        drive(paths.path3());

        intakeOff();
        drive(paths.path4());
        shoot(1.0, 1.5);

        drive(paths.path5());
    }
}
