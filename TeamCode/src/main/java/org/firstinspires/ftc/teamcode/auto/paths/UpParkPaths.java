package org.firstinspires.ftc.teamcode.auto.paths;

// paste the visualizer export below this line, then rename "public class Paths" to "public class UpParkPaths"
// the poses below are blank placeholders so it compiles, replace all of it with the export

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class UpParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.8105, 8.0915, 90);
    private final Pose path1 = poseFactory.of(9.7026, 96.022, 90.8913);
    private final Pose path1Control1 = poseFactory.of(54.3112, 28.5418, 0);
    private final Pose path1Control2 = poseFactory.of(10.3122, 56.8388, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1).tangent();
    }
}
