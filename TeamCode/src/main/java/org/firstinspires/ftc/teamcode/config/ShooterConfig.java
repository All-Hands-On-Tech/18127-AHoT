package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Shooter motors: full power while RB is held, off otherwise. No closed loop. */
@Config("03 Shooter")
public final class ShooterConfig {
    private ShooterConfig() {}

    /** Power while enabled; 1.0 is full power. */
    public static double POWER = 1.0;

    /** Set true if a motor runs the wrong way. */
    public static boolean REVERSE_LEFT = false;
    public static boolean REVERSE_RIGHT = false;
}
