package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Pinpoint odometry setup for TeleOp. Same numbers as pedro/Constants.java. Read at init, so re-init after changing.
 * X pod = forward-measuring pod, Y pod = strafe-measuring pod.
 */
@Config("07 Pinpoint")
public final class PinpointSetup {
    private PinpointSetup() {}

    /** How far sideways from the robot center the X (forward) pod is. Left of center is positive. Inches. */
    public static double X_POD_OFFSET_IN = 4.346201375309994;

    /** How far forward of the robot center the Y (strafe) pod is. Forward of center is positive. Inches. */
    public static double Y_POD_OFFSET_IN = 5.819332068119916;

    public static boolean X_POD_REVERSED = true;
    public static boolean Y_POD_REVERSED = false;
}
