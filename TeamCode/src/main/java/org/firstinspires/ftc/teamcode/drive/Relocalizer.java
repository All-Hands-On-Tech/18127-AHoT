package org.firstinspires.ftc.teamcode.drive;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/** Pose resets for TeleOp. Both snap the heading to the nearest 90 degrees. */
public final class Relocalizer {
    private static final double QUARTER_TURN = Math.PI / 2.0;

    private final Follower follower;

    public Relocalizer(Follower follower) {
        this.follower = follower;
    }

    /** Keeps the current x/y. */
    public void snapHeading() {
        Pose pose = follower.pose();
        setPose(new Pose(pose.x(), pose.y(), nearestQuarterTurn(pose.heading())));
    }

    /** Moves to the configured reference position. */
    public void snapHeadingAndMoveToReference() {
        Pose pose = follower.pose();
        setPose(new Pose(RobotConstants.RELOCALIZE_X, RobotConstants.RELOCALIZE_Y,
                nearestQuarterTurn(pose.heading())));
    }

    // Hold target follows the pose so the follower does not chase the old one
    private void setPose(Pose pose) {
        follower.setPose(pose);
        follower.hold(pose);
    }

    private static double nearestQuarterTurn(double heading) {
        return Angle.normalizeSigned(Math.round(heading / QUARTER_TURN) * QUARTER_TURN);
    }
}
