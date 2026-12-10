package org.firstinspires.ftc.teamcode.auto.paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class RedDownPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.2874, 133.4423, 270);
    private final Pose path1 = poseFactory.of(60.75, 120.75, 270);
    private final Pose point2Start = poseFactory.of(60.75, 120.75, 270);
    private final Pose point2 = poseFactory.of(46.75, 126.75, 270);
    private final Pose point2Control1 = poseFactory.of(46.75, 103.75, 0);
    private final Pose point3Start = poseFactory.of(46.75, 126.75, 270);
    private final Pose point3 = poseFactory.of(60.75, 120.75, 270);
    private final Pose point4 = poseFactory.of(10.75, 117.75, 180);
    private final Pose point4Control1 = poseFactory.of(48.75, 117.75, 0);

    public Pose startPose() { return start; }

    public Path path1() {
        return line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return curve(point3, point4Control1, point4).tangent();
    }
}
