package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Intake tuning. Driver 1 left bumper runs stage 1, right bumper runs stage 2. Changes apply live. */
@Config("02 Intake")
public final class IntakeConfig {
    private IntakeConfig() {}

    /** Power per stage while its bumper is held; 1.0 is full power. */
    public static double STAGE_1_POWER = 1.0;
    public static double STAGE_2_POWER = 1.0;

    /** Set true if a stage runs the wrong way. */
    public static boolean STAGE_1_REVERSED = false;
    public static boolean STAGE_2_REVERSED = false;

    /** When the shooter is on, each active intake stage is multiplied by this fraction (0.35 = 35%). */
    public static double SHOOTER_INTAKE_SCALE = 0.90;

    /** Left trigger past this runs both stages backwards (eject). */
    public static double TRIGGER_DEADBAND = 0.1;
}
