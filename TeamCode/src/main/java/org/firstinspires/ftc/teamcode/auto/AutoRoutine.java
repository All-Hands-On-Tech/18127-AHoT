package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

public interface AutoRoutine {
    String getName();
    Pose getStartPose();
    void init(RobotHardware hardware, Follower follower);
    void start();
    void update();
    boolean isComplete();
    void stop();
    String getStatus();
}
