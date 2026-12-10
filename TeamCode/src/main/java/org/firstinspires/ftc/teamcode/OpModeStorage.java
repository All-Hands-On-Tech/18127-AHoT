package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.Alliance;

// Passes values from auto to teleop. Statics stay alive until the app restarts,
// so each value is timestamped and ignored if it's too old.
public final class OpModeStorage {
    private OpModeStorage() {}

    // last alliance picked, teleop starts on this one
    public static Alliance alliance = Alliance.RED;

    private static Pose endPose;
    private static long endPoseMillis;

    private static boolean turretZeroSaved;
    private static int turretZeroTicks;
    private static long turretZeroMillis;

    // call in auto stop() so teleop starts where auto ended
    public static void saveEndPose(Pose pose) {
        if (pose == null) return;
        endPose = pose;
        endPoseMillis = System.currentTimeMillis();
    }

    // null if nothing saved or it's older than maxAgeSeconds
    public static Pose freshEndPose(double maxAgeSeconds) {
        if (endPose == null) return null;
        return ageSeconds(endPoseMillis) <= maxAgeSeconds ? endPose : null;
    }

    public static double endPoseAgeSeconds() {
        return endPose == null ? -1.0 : ageSeconds(endPoseMillis);
    }

    // encoder value where the turret is centered, kept between auto and teleop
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
