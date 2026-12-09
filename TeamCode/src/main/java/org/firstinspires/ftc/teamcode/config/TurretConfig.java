package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Turret manual control (driver 2 dpad left/right when hold is off) and hold position. Changes apply live.
 * Turret angle: positive = the direction dpad RIGHT turns it, 0 = where the turret was at init.
 */
@Config("04 Turret")
public final class TurretConfig {
    private TurretConfig() {}

    /** Power for the dpad buttons; 1.0 is full power. */
    public static double POWER = 1.0;

    /** Both servos spin the same way for the turret. Set true only if one must run opposite. */
    public static boolean RIGHT_REVERSED = false;

    // ---- Hold position (turret keeps pointing the same field direction while the robot rotates) ----

    /** REV Through Bore counts per encoder revolution. */
    public static double ENCODER_TICKS_PER_REV = 8192;

    /** Encoder revolutions per one turret revolution (gear ratio from turret to encoder). */
    public static double ENCODER_REVS_PER_TURRET_REV = 5.2;

    /**
     * MUST match the servos: hold dpad RIGHT and the turret angle in telemetry must go UP.
     * If it goes down, flip this. Wrong setting makes hold run away in one direction.
     */
    public static boolean ENCODER_REVERSED = false;

    /** Proportional gain: servo power per radian of error (1 rad is about 57 degrees). */
    public static double HOLD_KP = 1.2;

    /**
     * Feedforward: servo power per radian/second the robot spins. This is what keeps up with a spinning robot.
     * Spin the robot at a steady rate: too low and the turret lags behind, too high and it gets ahead.
     */
    public static double HOLD_KFF = 0.15;

    /** Smallest hold power. Keep low to reduce jumps and stalling. */
    public static double HOLD_MIN_POWER = 0.03;

    /** Largest power hold may use. */
    public static double HOLD_MAX_POWER = 0.45;

    /** Hold stops correcting inside this error, in degrees. */
    public static double HOLD_DEADBAND_DEG = 1.5;

    /** Smoothing for the robot spin speed, 0 to 1. Lower is smoother but slower to react. */
    public static double HEADING_RATE_FILTER = 0.3;

    /** Maximum hold power change per second. Provides smooth acceleration and reversal. */
    public static double HOLD_SLEW_PER_SEC = 1.25;

    /** Driver 2 dpad left/right hold trim step, in degrees per press. */
    public static double HOLD_OFFSET_STEP_DEG = 0.6;
}
