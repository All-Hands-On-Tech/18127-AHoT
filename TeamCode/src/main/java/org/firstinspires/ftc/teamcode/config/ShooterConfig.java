package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// shooter settings, can change these live in dashboard
@Config("03 Shooter")
public final class ShooterConfig {
    private ShooterConfig() {}

    // target speed in rpm
    public static double TARGET_RPM = 3000.0;

    // encoder ticks per motor rev
    public static double ENCODER_TICKS_PER_REV = 28.0;

    // hub velocity pidf, P and I help it speed back up after a shot
    public static double VELOCITY_P = 10.0;
    public static double VELOCITY_I = 3.0;
    public static double VELOCITY_D = 0.0;
    public static double VELOCITY_F = 0.0;

    // RT past this turns the shooter on
    public static double TRIGGER_THRESHOLD = 0.1;

    // flip if a motor spins the wrong way
    public static boolean REVERSE_LEFT = false;
    public static boolean REVERSE_RIGHT = false;
}
