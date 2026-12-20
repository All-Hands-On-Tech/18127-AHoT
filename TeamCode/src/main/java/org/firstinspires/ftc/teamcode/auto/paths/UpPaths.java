package org.firstinspires.ftc.teamcode.auto.paths;

// paste the visualizer export below this line, then rename "public class Paths" to "public class UpPaths"

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class UpPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.7053, 8.1294, 90);
    private final Pose path1 = poseFactory.of(56.5733, 14.4065, 90);
    private final Pose point2 = poseFactory.of(30.5761, 46.201, 0);
    private final Pose point2Segment2Start = poseFactory.of(30.5761, 46.201, -50.7284);
    private final Pose point2Segment2End = poseFactory.of(30.5761, 46.201, 0);
    private final Pose point3Start = poseFactory.of(30.5761, 46.201, 0);
    private final Pose point3 = poseFactory.of(15.3298, 46.5715, 0);
    private final Pose point4 = poseFactory.of(56.1742, 14.7242, 90);
    private final Pose point4Control1 = poseFactory.of(56.9236, 31.5654, 0);
    private final Pose point4Segment2Start = poseFactory.of(56.1742, 14.7242, -60.1289);
    private final Pose point4Segment2End = poseFactory.of(56.1742, 14.7242, 90);
    private final Pose point5 = poseFactory.of(11.4561, 92.5993, 90.2709);
    private final Pose point5Control1 = poseFactory.of(19.3899, 52.6294, 0);
    private final Pose point5Control2 = poseFactory.of(11.5617, 70.2697, 0);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).heading(Interpolator.piecewise().until(0.8005, Interpolator.tangent.reverse()).until(1, Interpolator.linear(point2Segment2Start, point2Segment2End)));
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).heading(Interpolator.piecewise().until(0.8469, Interpolator.tangent).until(1, Interpolator.linear(point4Segment2Start, point4Segment2End)));
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5Control2, point5).tangent();
    }
}
