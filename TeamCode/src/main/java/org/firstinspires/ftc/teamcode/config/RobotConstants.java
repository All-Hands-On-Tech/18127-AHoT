package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

@Config("RobotConstants")
public final class RobotConstants {
    private RobotConstants() {}

    // Hardware names
    public static String DRIVE_FRONT_LEFT = "";
    public static String DRIVE_FRONT_RIGHT = "";
    public static String DRIVE_BACK_LEFT = "";
    public static String DRIVE_BACK_RIGHT = "";

    // Auxiliaries
    public static String INTAKE_MOTOR = "";
    public static String AUXILIARY_MOTOR = "";
    public static String AUXILIARY_SERVO = "";

    // Drive tuning
    public static double DRIVE_SPEED_SCALE = 0.0;
    public static double STRAFE_SPEED_SCALE = 0.0;
    public static double TURN_SPEED_SCALE = 0.0;
}