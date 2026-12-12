package org.firstinspires.ftc.teamcode.auto.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.auto.paths.UpParkPaths;

// drive only, no mechanisms
@Autonomous(name = "Red Up Park", group = "Auto")
public class RedUpParkAuto extends AutoBase {
    private final UpParkPaths paths = new UpParkPaths();

    @Override
    protected Object paths() { return paths; }

    @Override
    protected void runAuto() {
        drive(paths.path1());
    }
}
