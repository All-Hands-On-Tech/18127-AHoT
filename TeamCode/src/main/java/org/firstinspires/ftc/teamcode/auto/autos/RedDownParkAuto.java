package org.firstinspires.ftc.teamcode.auto.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.auto.paths.DownParkPaths;

// drive only, no mechanisms
@Autonomous(name = "Red Down Park", group = "Auto")
public class RedDownParkAuto extends AutoBase {
    private final DownParkPaths paths = new DownParkPaths();

    @Override
    protected Object paths() { return paths; }

    @Override
    protected void runAuto() {
        drive(paths.path1());
    }
}
