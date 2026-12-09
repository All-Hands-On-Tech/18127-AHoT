package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Names must match the robot configuration on the Driver Station. Read at init, so re-init after changing. */
@Config("00 Hardware Names")
public final class HardwareNames {
    private HardwareNames() {}

    public static String DRIVE_FRONT_LEFT = "front_left";
    public static String DRIVE_FRONT_RIGHT = "front_right";
    public static String DRIVE_BACK_LEFT = "back_left";
    public static String DRIVE_BACK_RIGHT = "back_right";

    public static String INTAKE_STAGE_1 = "intp";
    public static String INTAKE_STAGE_2 = "inta";

    public static String SHOOTER_LEFT = "sl";
    public static String SHOOTER_RIGHT = "sr";

    public static String TURRET_SERVO_LEFT = "turretleft";
    public static String TURRET_SERVO_RIGHT = "turretright";
    /** REV Through Bore encoder; it shares the back_left motor port, so this is the name for that port. */
    public static String TURRET_ENCODER = "3";

    public static String PINPOINT = "pinpoint";

    public static String FLOWER_SERVO_LEFT = "flowerleft";
    public static String FLOWER_SERVO_RIGHT = "flowerright";

    public static String BLOCKER_SERVO = "blocker";
}
