package org.firstinspires.ftc.teamcode.auto.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.auto.PedroAuto;

/** Red/blue mirrored down-side autonomous structure. */
public final class RedDown implements PedroAuto.AutoPath {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(0.0, 0.0, 0.0);

    public static RedDown mirrored() { return new RedDown(); }

    public Path path1() { return Paths.line(start, start).linear(start, start); }

    @Override public Pose startPose() { return start; }

    @Override public Command plan(Follower follower) {
        return Commands.instant(() -> {});
    }
}