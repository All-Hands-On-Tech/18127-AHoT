package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Turret settings. Turret angle: 0 = where the turret sat when the robot was initialised (centered),
 * positive = the direction dpad RIGHT turns it (clockwise seen from above).
 * Hive coordinates are in Pedro field inches.
 */
@Config("04 Turret")
public final class TurretConfig {
    private TurretConfig() {}

    // ---- Hives (targets). The turret aims at whichever of the alliance's two is closer. ----
    public static double RED_HIVE_1_X = 57.53;
    public static double RED_HIVE_1_Y = 59.24;
    public static double RED_HIVE_2_X = 57.53;
    public static double RED_HIVE_2_Y = 84.59;
    public static double BLUE_HIVE_1_X = 84.43;
    public static double BLUE_HIVE_1_Y = 57.69;
    public static double BLUE_HIVE_2_X = 84.28;
    public static double BLUE_HIVE_2_Y = 81.63;

    /** The other hive must be this much closer (inches) before the turret switches to it. Stops flip-flopping. */
    public static double TARGET_SWITCH_MARGIN_IN = 3.0;

    // ---- Geometry ----
    /** Direction the shooter points, relative to robot forward, when the turret reads 0. Degrees, + = left. */
    public static double SHOOTER_ZERO_DEG = 0.0;

    /** Turret pivot position relative to the robot's tracking point, inches. Forward is +. */
    public static double PIVOT_FORWARD_IN = 0.0;

    /** Turret pivot position relative to the robot's tracking point, inches. Left is +. */
    public static double PIVOT_LEFT_IN = 0.0;

    // ---- Manual ----
    /** Servo power for manual dpad control. */
    public static double MANUAL_POWER = 1.0;

    /** Set true only if the right servo must spin opposite the left servo. */
    public static boolean RIGHT_REVERSED = false;

    // ---- Encoder ----
    /** REV Through Bore encoder counts per encoder revolution. */
    public static double ENCODER_TICKS_PER_REV = 8192;

    /** Encoder revolutions for one full turret revolution. */
    public static double ENCODER_REVS_PER_TURRET_REV = 5.2;

    /** Flip this if dpad RIGHT makes the turret angle in telemetry go DOWN. Tracking runs away if it is wrong. */
    public static boolean ENCODER_REVERSED = true;

    /** The saved turret zero (from the last Auto/TeleOp) is only trusted if that OpMode ended this recently. */
    public static double ZERO_HANDOFF_MAX_AGE_S = 180.0;

    // ---- Tracking control: basic position PID ----
    /** Proportional gain. Increase if the turret is too slow; decrease if it oscillates. */
    public static double PID_P = 0.008;

    /** Integral gain. Increase only for a small persistent offset; decrease to prevent windup/slow drift. */
    public static double PID_I = 0.0;

    /** Derivative gain. Increase to damp overshoot; decrease if it chatters or reacts to encoder noise. */
    public static double PID_D = 0.0015;

    /** Derivative filter strength, 0 to 1. Lower is smoother but slower; 0.2 is a good start for servo noise. */
    public static double PID_D_FILTER = 0.2;

    /** Limits accumulated integral error and helps prevent integrator windup. */
    public static double PID_I_LIMIT_DEG = 20.0;

    /** Optional feedforward power per degree/second of target movement. */
    public static double AIM_FEEDFORWARD = 0.0;

    /** Smallest power that makes the servos actually move; used whenever tracking wants any movement. */
    public static double AIM_MIN_POWER = 0.05;

    /** Highest tracking power. */
    public static double AIM_MAX_POWER = 1.0;

    /** Aim error below this many degrees counts as aimed (no correction). */
    public static double AIM_DEADBAND_DEG = 1.5;

    /** Dpad left/right adjustment applied to the tracked aim, in degrees per press. */
    public static double AIM_TRIM_STEP_DEG = 3.0;

    /** Smoothing for target and turret speed readings, 0 to 1. Lower is smoother but slower to react. */
    public static double RATE_FILTER = 0.3;

    // ---- Safety: tracking switches itself off if the turret will not move the way it is driven ----
    /** Power at or above this counts as "really driving" for the stall check. */
    public static double STALL_POWER = 0.3;

    /** Driving at STALL_POWER for this long without moving STALL_PROGRESS_DEG trips the fault. */
    public static double STALL_SECONDS = 0.8;
    public static double STALL_PROGRESS_DEG = 3.0;
}
