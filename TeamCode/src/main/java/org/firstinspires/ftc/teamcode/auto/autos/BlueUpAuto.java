package org.firstinspires.ftc.teamcode.auto.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.Alliance;

// same steps as Red Up, paths get mirrored for blue
@Autonomous(name = "Blue Up", group = "Auto")
public class BlueUpAuto extends RedUpAuto {
    @Override
    protected Alliance alliance() { return Alliance.BLUE; }
}
