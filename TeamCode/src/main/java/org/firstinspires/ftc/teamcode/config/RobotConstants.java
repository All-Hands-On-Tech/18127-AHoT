package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

@Config("RobotConstants")
public final class RobotConstants {
    private RobotConstants() {}

    // Hardware names
    public static String FRONT_LEFT = "front_left";
    public static String FRONT_RIGHT = "front_right";
    public static String BACK_LEFT = "back_left";
    public static String BACK_RIGHT = "back_right";
    public static String INTAKE_PRIMARY = "intp";
    public static String INTAKE_SECONDARY = "inta";
    public static String SHOOTER_LEFT = "sl";
    public static String SHOOTER_RIGHT = "sr";
    public static String TURRET_SERVO_LEFT = "turretleft";
    public static String TURRET_SERVO_RIGHT = "turretright";
    public static String TURRET_ENCODER = "turret_encoder";
    public static String FLOWER_SERVO_LEFT = "flowerleft";
    public static String FLOWER_SERVO_RIGHT = "flowerright";
    public static String BLOCKER_SERVO_LEFT = "blockerleft";
    public static String BLOCKER_SERVO_RIGHT = "blockerright";

    // Directions, applied at init
    public static boolean FRONT_LEFT_REVERSED = true;
    public static boolean FRONT_RIGHT_REVERSED = false;
    public static boolean BACK_LEFT_REVERSED = true;
    public static boolean BACK_RIGHT_REVERSED = false;
    public static boolean INTAKE_SECONDARY_REVERSED = false;
    public static boolean SHOOTER_RIGHT_REVERSED = true;
    public static boolean TURRET_ENCODER_REVERSED = false;

    // Driver controls
    public static double DRIVE_SPEED_SCALE = 1.0;
    public static double STRAFE_SPEED_SCALE = 1.0;
    public static double TURN_SPEED_SCALE = 1.0;
    public static double TRIGGER_THRESHOLD = 0.1;

    // Intake and flower
    public static double INTAKE_POWER = 1.0;
    public static double FLOWER_LEFT_UP_POSITION = 0.0;
    public static double FLOWER_LEFT_DOWN_POSITION = 1.0;
    public static double FLOWER_RIGHT_UP_POSITION = 0.0;
    public static double FLOWER_RIGHT_DOWN_POSITION = 1.0;

    // Blocker positions
    public static double BLOCKER_LEFT_OPEN_POSITION = 0.0;
    public static double BLOCKER_LEFT_CLOSED_POSITION = 1.0;
    public static double BLOCKER_RIGHT_OPEN_POSITION = 0.0;
    public static double BLOCKER_RIGHT_CLOSED_POSITION = 1.0;

    // Shooter (velocity in encoder ticks per second)
    public static double SHOOTER_TARGET_VELOCITY = 1180.0;
    public static double SHOOTER_MAX_POWER = 1.0;
    public static double SHOOTER_P = 0.002;
    public static double SHOOTER_I = 0.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = 0.0008;
    public static double SHOOTER_I_LIMIT = 0.3;
    public static double SHOOTER_BANG_THRESHOLD = 150.0;

    // Turret
    public static double TURRET_TARGET_X = 72.0;
    public static double TURRET_TARGET_Y = 72.0;
    // REV Through Bore reads 8192 ticks per rev; multiply by the gear ratio if it is not on the turret shaft
    public static double TURRET_TICKS_PER_REV = 8192.0;
    public static double TURRET_AIM_OFFSET_DEG = 0.0;
    public static double TURRET_P = 1.0;
    public static double TURRET_MAX_POWER = 1.0;
    public static double TURRET_DEADBAND_DEG = 1.0;
    public static double TURRET_POWER_SIGN = 1.0;
    public static double TURRET_MANUAL_POWER = 0.35;

    // Relocalize reference position (driver 2, B)
    public static double RELOCALIZE_X = 9.1;
    public static double RELOCALIZE_Y = 9.1;
}
