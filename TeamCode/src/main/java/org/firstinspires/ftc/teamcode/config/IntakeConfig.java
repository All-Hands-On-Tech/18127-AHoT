package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Intake tuning. Both stages run together. Changes apply live. */
@Config("02 Intake")
public final class IntakeConfig {
    private IntakeConfig() {}

    /** Power per stage while a trigger is held; 1.0 is full power. */
    public static double STAGE_1_POWER = 1.0;
    public static double STAGE_2_POWER = 1.0;

    /** Set true if a stage runs the wrong way. */
    public static boolean STAGE_1_REVERSED = false;
    public static boolean STAGE_2_REVERSED = false;

    /** Trigger value that turns the intake fully on. */
    public static double TRIGGER_DEADBAND = 0.1;
}
