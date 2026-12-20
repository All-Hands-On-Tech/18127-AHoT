package org.firstinspires.ftc.teamcode.auto.paths;

// paste the visualizer export below this line, then rename "public class Paths" to "public class DownParkPaths"
// the poses below are blank placeholders so it compiles, replace all of it with the export

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class DownParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62.4963, 133.6253, 90);
    private final Pose path1 = poseFactory.of(9.977, 119.3537, 90);
    private final Pose path1Control1 = poseFactory.of(56.353, 108.017, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
