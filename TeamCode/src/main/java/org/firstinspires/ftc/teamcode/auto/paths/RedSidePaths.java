package org.firstinspires.ftc.teamcode.auto.paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/** Placeholder until the Red Side visualizer export is provided. */
public class RedSidePaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(72, 72, 270);

    public Pose startPose() { return start; }
}
