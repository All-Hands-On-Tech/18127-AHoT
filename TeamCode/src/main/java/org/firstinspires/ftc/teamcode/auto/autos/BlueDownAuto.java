package org.firstinspires.ftc.teamcode.auto.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.Alliance;

// same steps as Red Down, paths get mirrored for blue
@Autonomous(name = "Blue Down", group = "Auto")
public class BlueDownAuto extends RedDownAuto {
    @Override
    protected Alliance alliance() { return Alliance.BLUE; }
}
