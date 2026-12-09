package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Blocker servo positions, 0.0 to 1.0. Changes apply live. */
@Config("06 Blocker")
public final class BlockerConfig {
    private BlockerConfig() {}

    public static double POSITION_UP = 0.15;
    public static double POSITION_DOWN = 0.0;
    /** Where the blocker goes at init. */
    public static boolean START_UP = false;
}
