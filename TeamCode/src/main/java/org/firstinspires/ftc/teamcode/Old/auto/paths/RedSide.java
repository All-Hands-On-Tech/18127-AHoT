package org.firstinspires.ftc.teamcode.old.auto.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.old.auto.Auxiliaries;
import org.firstinspires.ftc.teamcode.old.auto.PedroAuto;

import static com.pedropathing.ivy.groups.Groups.sequential;

/**
 * Red alliance, side auto.
 */
public final class RedSide implements PedroAuto.AutoPath {

    public static RedSide mirrored() {
        return new RedSide();
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53.7903, 8.0379, 90);
    private final Pose path1 = poseFactory.of(56.5733, 14.4065, 90);
    private final Pose point2 = poseFactory.of(25.4523, 46.75, 0);
    private final Pose point2Segment2Start = poseFactory.of(25.4523, 46.75, -46.1035);
    private final Pose point2Segment2End = poseFactory.of(25.4523, 46.75, 0);
    private final Pose point3Start = poseFactory.of(25.4523, 46.75, 0);
    private final Pose point3 = poseFactory.of(17.8918, 46.846, 0);
    private final Pose point4 = poseFactory.of(56.1742, 14.7242, 90);
    private final Pose point4Control1 = poseFactory.of(56.9236, 31.5654, 0);
    private final Pose point4Segment2Start = poseFactory.of(56.1742, 14.7242, -62.6484);
    private final Pose point4Segment2End = poseFactory.of(56.1742, 14.7242, 90);
    private final Pose point5 = poseFactory.of(9.3238, 91.9552, 86.8997);
    private final Pose point5Control1 = poseFactory.of(19.3899, 52.6294, 0);
    private final Pose point5Control2 = poseFactory.of(8.0848, 69.0803, 0);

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
    @Override
    public Pose startPose() {
        return start;
    }

    @Override
    public Command plan(Follower follower) {
        return sequential(
                Auxiliaries.shooterOn(0.0, 2, true),
                Auxiliaries.intakeCarry(),
                PedroCommands.follow(follower, path1()),
                Auxiliaries.shoot(0.0, 2.5, 0.35),
                PedroCommands.follow(follower, path2()),
                Auxiliaries.flowerRampDown(0.0, 1.0, true),
                PedroCommands.follow(follower, path3()),
                Auxiliaries.intakeOn(0.0, 2.5, true, false, 0.0),
                Auxiliaries.intakeCarry(),
                PedroCommands.follow(follower, path4()),
                Auxiliaries.intakeOff(0.6, true),
                Auxiliaries.shoot(0.0, 3.5, 0.0),
                PedroCommands.follow(follower, path5())
        );
    }
}
