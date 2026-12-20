package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// flower servo positions (0-1), used by both teleop and auto
@Config("05 Flower")
public final class FlowerConfig {
    private FlowerConfig() {}

    public static double LEFT_UP = 1.0;
    public static double LEFT_DOWN = 0.74;
    public static double RIGHT_UP = 1.0;
    public static double RIGHT_DOWN = 0.85;

    // smoothing so the flower eases into place instead of slamming and overshooting.
    // the servos have no position feedback, so this moves the commanded position
    // toward the target a bit each loop instead of jumping straight there.
    public static boolean SMOOTHING = true;
    // how hard it pulls toward the target. higher = faster, lower = softer landing
    public static double KP = 12;
    // cap on how fast it moves, in servo position per second (0.26 travel at 1.0 takes ~0.26s)
    public static double MAX_SPEED = 1.0;
    // slowest it moves so it doesn't crawl forever at the end
    public static double MIN_SPEED = 0.05;
    // close enough, snap to the target
    public static double TOLERANCE = 0.002;
}
