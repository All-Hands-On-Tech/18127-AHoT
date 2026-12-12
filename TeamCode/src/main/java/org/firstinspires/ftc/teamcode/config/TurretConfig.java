package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// turret angle: 0 is centered at init, positive is the way dpad right turns it (cw from above)
// hive positions are in pedro field inches
@Config("04 Turret")
public final class TurretConfig {
    private TurretConfig() {}

    // hives, turret aims at whichever one is closer
    public static double RED_HIVE_1_X = 57.53;
    public static double RED_HIVE_1_Y = 59.24;
    public static double RED_HIVE_2_X = 57.53;
    public static double RED_HIVE_2_Y = 84.59;
    public static double BLUE_HIVE_1_X = 84.43;
    public static double BLUE_HIVE_1_Y = 57.69;
    public static double BLUE_HIVE_2_X = 84.28;
    public static double BLUE_HIVE_2_Y = 81.63;

    // other hive has to be this many inches closer before we switch (stops flip flopping)
    public static double TARGET_SWITCH_MARGIN_IN = 3.0;

    // geometry
    // where the shooter points when the turret reads 0, degrees, + is left
    public static double SHOOTER_ZERO_DEG = 0.0;

    // turret pivot offset from robot center in inches, + is forward
    public static double PIVOT_FORWARD_IN = 0.0;

    // turret pivot offset from robot center in inches, + is left
    public static double PIVOT_LEFT_IN = 0.0;

    // rotation limits, degrees from center (0 = where it was at init)
    // the turret won't drive past these in manual or tracking. needs the encoder
    public static boolean LIMITS_ENABLED = true;
    public static double MIN_ANGLE_DEG = -20.0;
    public static double MAX_ANGLE_DEG = 20.0;

    // manual
    // power for dpad control
    public static double MANUAL_POWER = 1.0;

    // flip if the right servo needs to spin opposite the left
    public static boolean RIGHT_REVERSED = false;

    // encoder
    // through bore ticks per rev
    public static double ENCODER_TICKS_PER_REV = 8192;

    // encoder revs per turret rev
    public static double ENCODER_REVS_PER_TURRET_REV = 5.2;

    // flip if dpad right makes the angle go down, tracking runs away if this is wrong
    public static boolean ENCODER_REVERSED = true;

    // only use the saved turret zero if the last opmode ended this recently
    public static double ZERO_HANDOFF_MAX_AGE_S = 180.0;

    // tracking pid
    // raise if too slow, lower if it oscillates
    public static double PID_P = 0.008;

    // only raise if it sits a little off target
    public static double PID_I = 0.0;

    // raise to stop overshoot, lower if it gets jittery
    public static double PID_D = 0.0015;

    // d filter 0-1, lower is smoother but slower
    public static double PID_D_FILTER = 0.2;

    // cap on the integral so it doesnt wind up
    public static double PID_I_LIMIT_DEG = 20.0;

    // extra power per deg/s the target is moving
    public static double AIM_FEEDFORWARD = 0.0;

    // min power that actually moves the servos
    public static double AIM_MIN_POWER = 0.05;

    // max tracking power
    public static double AIM_MAX_POWER = 1.0;

    // close enough, no correction under this many degrees
    public static double AIM_DEADBAND_DEG = 1.5;

    // degrees of trim per dpad press while tracking
    public static double AIM_TRIM_STEP_DEG = 3.0;

    // speed smoothing 0-1, lower is smoother but slower
    public static double RATE_FILTER = 0.3;

    // stall check, turns tracking off if the turret isnt moving
    // power above this counts as actually driving
    public static double STALL_POWER = 0.3;

    // how long it can push without moving before it gives up
    public static double STALL_SECONDS = 0.8;
    public static double STALL_PROGRESS_DEG = 3.0;
}
