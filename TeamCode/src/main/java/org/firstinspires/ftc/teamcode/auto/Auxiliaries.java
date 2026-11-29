package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Scaffold for new robot autonomous actions. */
public final class Auxiliaries {
    private Auxiliaries() {}

    private static RobotHardware hardware;

    public static void init(HardwareMap map) {
        hardware = new RobotHardware(map);
    }

    public static void shutdown() {
        if (hardware != null) hardware.stopMechanisms();
    }
}
