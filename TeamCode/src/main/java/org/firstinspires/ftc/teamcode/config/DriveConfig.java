package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Drive and start-of-TeleOp settings. Everything here applies live except where noted. */
@Config("01 Drive")
public final class DriveConfig {
    private DriveConfig() {}

    // ---- Stick scaling. Flip a sign if that axis drives the wrong way. ----
    public static double SPEED_FORWARD = 1.0;
    public static double SPEED_STRAFE = -1.0;
    public static double SPEED_TURN = -1.0;

    /**
     * Field direction that pushing the left stick forward drives toward, in degrees counter-clockwise from the
     * field's +X axis (0 = +X, 90 = +Y, 180 = -X, 270 = -Y). Set it to the way your driver is facing.
     */
    public static double FIELD_FORWARD_DEG_RED = 0.0;
    public static double FIELD_FORWARD_DEG_BLUE = 0.0;

    // ---- Where TeleOp thinks the robot starts when no Auto ran just before. Read at init / alliance change / start. ----
    public static double RED_START_X = 53.79;
    public static double RED_START_Y = 8.04;
    public static double RED_START_HEADING_DEG = 90.0;
    public static double BLUE_START_X = 90.21;
    public static double BLUE_START_Y = 8.04;
    public static double BLUE_START_HEADING_DEG = 90.0;

    /** An Auto's end pose is used as the TeleOp start only if the Auto stopped this many seconds ago or less. */
    public static double AUTO_HANDOFF_MAX_AGE_S = 180.0;
}
