package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Drive tuning. Everything here applies live. */
@Config("01 Drive")
public final class DriveConfig {
    private DriveConfig() {}

    public static double SPEED_FORWARD = 1.0;
    public static double SPEED_STRAFE = -1.0;
    public static double SPEED_TURN = -1.0;

    public static boolean REVERSE_FRONT_LEFT = true;
    public static boolean REVERSE_FRONT_RIGHT = false;
    public static boolean REVERSE_BACK_LEFT = true;
    public static boolean REVERSE_BACK_RIGHT = false;
}
