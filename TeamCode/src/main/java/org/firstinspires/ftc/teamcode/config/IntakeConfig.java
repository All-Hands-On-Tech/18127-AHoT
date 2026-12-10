package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// driver 1: LB runs stage 1, RB runs stage 2
@Config("02 Intake")
public final class IntakeConfig {
    private IntakeConfig() {}

    // power while the bumper is held (1.0 = full)
    public static double STAGE_1_POWER = 1.0;
    public static double STAGE_2_POWER = 1.0;

    // flip if a stage spins the wrong way
    public static boolean STAGE_1_REVERSED = false;
    public static boolean STAGE_2_REVERSED = false;

    // intake power gets multiplied by this while the shooter is on
    public static double SHOOTER_INTAKE_SCALE = 0.90;

    // LT past this runs both stages backwards
    public static double TRIGGER_DEADBAND = 0.1;
}
