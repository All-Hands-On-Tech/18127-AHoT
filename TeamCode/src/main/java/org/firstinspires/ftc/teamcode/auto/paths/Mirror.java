package org.firstinspires.ftc.teamcode.auto.paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import java.lang.reflect.Field;

// works with pasted visualizer exports so they don't need any edits
public final class Mirror {
    private static final double FIELD_SIZE = 144.0;
    private static final PoseFactory DEGREES = PoseFactory.degrees();

    private Mirror() {}

    // flips one pose across the middle of the field (x = 72) for blue
    public static Pose flip(Pose p) {
        return DEGREES.of(FIELD_SIZE - p.x(), p.y(), 180.0 - Math.toDegrees(p.heading()));
    }

    // flips every Pose field in a pasted paths class. the path methods build from
    // these fields, so every path comes out mirrored too
    public static void flipAll(Object paths) {
        for (Field f : paths.getClass().getDeclaredFields()) {
            if (f.getType() != Pose.class) continue;
            try {
                f.setAccessible(true);
                f.set(paths, flip((Pose) f.get(paths)));
            } catch (IllegalAccessException e) {
                throw new RuntimeException("couldn't mirror " + f.getName(), e);
            }
        }
    }

    // reads the "start" pose out of a pasted paths class
    public static Pose start(Object paths) {
        try {
            Field f = paths.getClass().getDeclaredField("start");
            f.setAccessible(true);
            return (Pose) f.get(paths);
        } catch (ReflectiveOperationException e) {
            throw new RuntimeException("paths class needs a pose called start", e);
        }
    }
}
