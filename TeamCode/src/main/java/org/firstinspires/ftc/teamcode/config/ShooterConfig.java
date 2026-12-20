package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

// shooter settings, can change these live in dashboard
@Config("03 Shooter")
public final class ShooterConfig {
    private ShooterConfig() {}

    // target speed in rpm
    public static double TARGET_RPM = 2700.0;

    // encoder ticks per motor rev
    public static double ENCODER_TICKS_PER_REV = 28.0;

    // which encoder the speed loop reads: 0 = left, 1 = right, 2 = average of both.
    // use the one that shows a real rpm in telemetry. only use 2 if both read right
    public static int ENCODER_SOURCE = 0;

    // speed pidf. one loop drives both motors with the same power.
    // error is in rpm, output is motor power (0-1)
    // F: power per rpm, start around 1 / (motor max rpm), 6000 rpm motor -> 0.00017
    public static double F = 0.00017;
    // P: extra power per rpm of error, raise if it's slow to get to speed
    public static double P = 0.00016;
    // I: fixes a speed that sits a bit low, keep small
    public static double I = 0.0;
    // D: usually leave at 0
    public static double D = 0.0;
    // cap on the I term in power so it can't wind up
    public static double I_LIMIT = 0.2;

    // RT past this turns the shooter on
    public static double TRIGGER_THRESHOLD = 0.1;

    // seconds after RT is pressed before the intake and transfer start feeding
    public static double FEED_DELAY = 1.0;

    // flip if a motor spins the wrong way
    public static boolean REVERSE_LEFT = false;
    public static boolean REVERSE_RIGHT = false;

    // power added to each motor on top of the loop output, can be negative (0.05 = 5% more)
    public static double LEFT_OFFSET = 0.0;
    public static double RIGHT_OFFSET = 0.02;

    // auto balance, matches the two motor speeds by itself. needs both encoders working
    public static boolean AUTO_BALANCE = true;
    // how fast it corrects, power per second per rpm of difference. raise if slow, lower if it wobbles
    public static double BALANCE_GAIN = 0.0001;
    // most power difference it's allowed to put between the motors
    public static double BALANCE_LIMIT = 0.2;
    // only corrects once both motors are above this fraction of target rpm
    public static double BALANCE_MIN_FRACTION = 0.5;
}
