package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// drive settings and where teleop starts
@Config("01 Drive")
public final class DriveConfig {
    private DriveConfig() {}

    // stick speeds, flip the sign if an axis goes the wrong way
    public static double SPEED_FORWARD = 1.0;
    public static double SPEED_STRAFE = -1.0;
    public static double SPEED_TURN = -1.0;

    // which way stick forward drives on the field, degrees ccw from +X (0 = +X, 90 = +Y)
    // set it to the way the driver is facing
    public static double FIELD_FORWARD_DEG_RED = 0.0;
    public static double FIELD_FORWARD_DEG_BLUE = 0.0;

    // teleop start pose if auto didnt just run
    public static double RED_START_X = 53.79;
    public static double RED_START_Y = 8.04;
    public static double RED_START_HEADING_DEG = 90.0;
    public static double BLUE_START_X = 90.21;
    public static double BLUE_START_Y = 8.04;
    public static double BLUE_START_HEADING_DEG = 90.0;

    // wall point for relocalizing (driver 2 dpad down)
    public static double RED_RELOCALIZE_X = 8.17;
    public static double RED_RELOCALIZE_Y = 133.15;
    public static double BLUE_RELOCALIZE_X = 133.43;
    public static double BLUE_RELOCALIZE_Y = 8.17;

    // only use the auto end pose if auto ended within this many seconds
    public static double AUTO_HANDOFF_MAX_AGE_S = 180.0;
}
