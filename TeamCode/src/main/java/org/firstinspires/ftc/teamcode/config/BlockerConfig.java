package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// blocker servo positions (0-1). closed by default, open while driver 2 holds A
// swap the numbers if it goes the wrong way
@Config("06 Blocker")
public final class BlockerConfig {
    private BlockerConfig() {}

    public static double POSITION_OPEN = 0.15;
    public static double POSITION_CLOSED = 0.0;
}
