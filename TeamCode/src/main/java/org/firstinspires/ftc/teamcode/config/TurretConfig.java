package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Turret manual control (driver 2 dpad left/right). Changes apply live. */
@Config("04 Turret")
public final class TurretConfig {
    private TurretConfig() {}

    /** Power for the dpad buttons; 1.0 is full power. */
    public static double POWER = 1.0;

    /** Set true if the right servo must run opposite to the left. */
    public static boolean RIGHT_REVERSED = true;
}
