package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.Alliance;

/**
 * Values handed from one OpMode to the next (Auto to TeleOp). They live as long as the Robot Controller app runs,
 * so every handoff carries a timestamp and is ignored once it is older than the limit the reader passes in.
 */
public final class OpModeStorage {
    private OpModeStorage() {}

    /** Last alliance picked. TeleOp starts with this selected. */
    public static Alliance alliance = Alliance.RED;

    private static Pose endPose;
    private static long endPoseMillis;

    private static boolean turretZeroSaved;
    private static int turretZeroTicks;
    private static long turretZeroMillis;

    /** Call from an Auto's stop() so TeleOp can start from where the robot ended. */
    public static void saveEndPose(Pose pose) {
        if (pose == null) return;
        endPose = pose;
        endPoseMillis = System.currentTimeMillis();
    }

    /** The saved end pose, or null if there is none or it is older than maxAgeSeconds. */
    public static Pose freshEndPose(double maxAgeSeconds) {
        if (endPose == null) return null;
        return ageSeconds(endPoseMillis) <= maxAgeSeconds ? endPose : null;
    }

    public static double endPoseAgeSeconds() {
        return endPose == null ? -1.0 : ageSeconds(endPoseMillis);
    }

    /** Saves which encoder reading means "turret centered", so the zero survives going from Auto to TeleOp. */
    public static void saveTurretZero(int ticks) {
        turretZeroSaved = true;
        turretZeroTicks = ticks;
        turretZeroMillis = System.currentTimeMillis();
    }

    public static boolean hasFreshTurretZero(double maxAgeSeconds) {
        return turretZeroSaved && ageSeconds(turretZeroMillis) <= maxAgeSeconds;
    }

    public static int turretZeroTicks() {
        return turretZeroTicks;
    }

    private static double ageSeconds(long millis) {
        return (System.currentTimeMillis() - millis) / 1000.0;
    }
}
