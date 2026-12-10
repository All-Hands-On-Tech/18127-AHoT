package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Flywheel tuning. Dashboard values are static and live-tunable. */
@Config("03 Shooter")
public final class ShooterConfig {
    private ShooterConfig() {}

    /** Target flywheel speed in RPM. */
    public static double TARGET_RPM = 3000.0;

    /** Motor encoder counts per complete flywheel/motor revolution. */
    public static double ENCODER_TICKS_PER_REV = 28.0;

    /** RevHub velocity PIDF coefficients. P and I recover after a game piece slows the wheel. */
    public static double VELOCITY_P = 10.0;
    public static double VELOCITY_I = 3.0;
    public static double VELOCITY_D = 0.0;
    public static double VELOCITY_F = 0.0;

    /** Right trigger past this value turns the shooter on. */
    public static double TRIGGER_THRESHOLD = 0.1;

    /** Set true if a motor runs the wrong way. */
    public static boolean REVERSE_LEFT = false;
    public static boolean REVERSE_RIGHT = false;
}
