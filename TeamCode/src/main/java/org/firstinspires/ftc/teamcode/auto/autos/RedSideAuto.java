package org.firstinspires.ftc.teamcode.auto.autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.auto.AutoRoutine;
import org.firstinspires.ftc.teamcode.auto.paths.RedSidePaths;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Red Side is parked safely until its visualizer export is added. */
public class RedSideAuto implements AutoRoutine {
    private enum State {
        READY,
        WAITING_FOR_PATHS
    }

    private final RedSidePaths paths = new RedSidePaths();
    private Follower follower;
    private AutoActions aux;
    private State state;
    private boolean started;

    @Override public String getName() { return "Red Side"; }
    @Override public Pose getStartPose() { return paths.startPose(); }

    @Override
    public void init(RobotHardware hardware, Follower follower) {
        this.follower = follower;
        this.aux = new AutoActions(hardware, follower);
        state = State.READY;
        follower.setPose(getStartPose());
    }

    @Override
    public void start() {
        if (started) return;
        started = true;
        state = State.WAITING_FOR_PATHS;
        follower.update();
    }

    @Override
    public void update() {
        if (!started) return;
        follower.update();
        aux.update();
    }

    @Override public boolean isComplete() { return false; }

    @Override
    public void stop() {
        if (aux != null) aux.stop();
    }

    @Override public String getStatus() { return state == State.READY ? "READY" : "WAITING FOR RED SIDE VISUALIZER EXPORT"; }
}
