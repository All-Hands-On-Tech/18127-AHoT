package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Simple turret tuning. Positive turret angle means dpad RIGHT.
 * Tracking automatically aims at the closest game piece/goal point.
 */
@Config("04 Turret")
public final class TurretConfig {
    private TurretConfig() {}

    /** Servo power for manual dpad control. */
    public static double MANUAL_POWER = 1.0;

    /** Set true only if the right servo must spin opposite the left servo. */
    public static boolean RIGHT_REVERSED = false;

    /** REV Through Bore encoder counts per encoder revolution. */
    public static double ENCODER_TICKS_PER_REV = 8192;

    /** Encoder revolutions for one full turret revolution. */
    public static double ENCODER_REVS_PER_TURRET_REV = 5.2;

    /** Flip this if dpad RIGHT makes the encoder/turret angle decrease. */
    public static boolean ENCODER_REVERSED = false;

    /** Tracking correction: power per degree of aim error. */
    public static double AIM_STRENGTH = 0.012;

    /** Highest tracking power. */
    public static double AIM_MAX_POWER = 1.0;

    /** Servo power change limit per second. Lower is smoother. */
    public static double AIM_SMOOTHNESS = 1.25;

    /** Smallest aim-error correction before the turret considers itself aimed. */
    public static double AIM_DEADBAND_DEG = 1.5;

    /** Dpad left/right adjustment applied to tracking aim, in degrees per press. */
    public static double AIM_TRIM_STEP_DEG = 3.0;
}
