package org.firstinspires.ftc.teamcode.auto.autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.auto.AutoRoutine;
import org.firstinspires.ftc.teamcode.auto.paths.RedUpPaths;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

public class RedUpAuto implements AutoRoutine {
    private enum State {
        PATH_1,
        PATH_2,
        PATH_3,
        PATH_4,
        PATH_5,
        DONE
    }

    private final RedUpPaths paths = new RedUpPaths();
    private Follower follower;
    private AutoActions aux;
    private State state;
    private boolean started;
    private boolean complete;

    @Override public String getName() { return "Red Up"; }
    @Override public Pose getStartPose() { return paths.startPose(); }

    @Override
    public void init(RobotHardware hardware, Follower follower) {
        this.follower = follower;
        this.aux = new AutoActions(hardware, follower);
        state = State.PATH_1;
        follower.setPose(getStartPose());
    }

    @Override
    public void start() {
        if (started) return;
        started = true;
        complete = false;
        state = State.PATH_1;
        follower.update();
        aux.shooterOn();
        followPath1();
    }

    @Override
    public void update() {
        if (!started || complete) return;

        follower.update();
        aux.update();

        switch (state) {
            case PATH_1:
                if (follower.atParametricEnd()) followPath2();
                break;
            case PATH_2:
                if (follower.atParametricEnd()) followPath3();
                break;
            case PATH_3:
                if (follower.atParametricEnd()) followPath4();
                break;
            case PATH_4:
                if (follower.atParametricEnd()) followPath5();
                break;
            case PATH_5:
                if (follower.atParametricEnd()) finish();
                break;
            case DONE:
                break;
        }
    }

    public void followPath1() {
        state = State.PATH_1;
        follower.follow(paths.path1());
    }

    public void followPath2() {
        aux.intakeIn();
        state = State.PATH_2;
        follower.follow(paths.path2());
    }

    public void followPath3() {
        aux.intakeOff();
        state = State.PATH_3;
        follower.follow(paths.path3());
    }

    public void followPath4() {
        aux.intakeIn();
        state = State.PATH_4;
        follower.follow(paths.path4());
    }

    public void followPath5() {
        aux.intakeOff();
        aux.shooterOn();
        state = State.PATH_5;
        follower.follow(paths.path5());
    }

    public void finish() {
        aux.intakeOff();
        complete = true;
        state = State.DONE;
    }

    @Override public boolean isComplete() { return complete; }

    @Override
    public void stop() {
        if (aux != null) aux.stop();
    }

    @Override public String getStatus() { return started ? state.name() : "READY"; }
}
