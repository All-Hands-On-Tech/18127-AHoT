package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Flower servo positions, 0.0 to 1.0. Changes apply live. */
@Config("05 Flower")
public final class FlowerConfig {
    private FlowerConfig() {}

    public static double LEFT_UP = 0.0;
    public static double LEFT_DOWN = -0.1;
    public static double RIGHT_UP = 0.0;
    public static double RIGHT_DOWN = -0.1;
}
