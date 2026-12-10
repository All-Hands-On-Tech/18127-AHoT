package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Blocker servo positions, 0.0 to 1.0. Changes apply live.
 * The blocker is closed at rest and open only while driver 2 holds A. If it moves the wrong way, swap the two numbers.
 */
@Config("06 Blocker")
public final class BlockerConfig {
    private BlockerConfig() {}

    public static double POSITION_OPEN = 0.15;
    public static double POSITION_CLOSED = 0.0;
}
