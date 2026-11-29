package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.auto.paths.RedDown;
import org.firstinspires.ftc.teamcode.auto.paths.RedSide;
import org.firstinspires.ftc.teamcode.auto.paths.RedUp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Main autonomous OpMode scaffold for the new robot. */
@Autonomous(name = "Auto: New Robot", group = "Main")
public class PedroAuto extends LinearOpMode {

    public interface AutoPath {
        Pose startPose();
        Command plan(Follower follower);
    }

    private enum Side { UP, DOWN, SIDE }

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Auxiliaries.init(hardwareMap);

        Side side = Side.UP;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up) side = Side.UP;
            if (gamepad1.dpad_down) side = Side.DOWN;
            if (gamepad1.dpad_left) side = Side.SIDE;
            telemetry.addData("Selected path", side.name());
            telemetry.update();
            sleep(20);
        }

        if (isStopRequested()) return;

        AutoPath plan;
        if (side == Side.UP) plan = new RedUp();
        else if (side == Side.DOWN) plan = new RedDown();
        else plan = new RedSide();

        follower.setPose(plan.startPose());
        com.pedropathing.ivy.Scheduler.schedule(plan.plan(follower));

        while (opModeIsActive()) {
            follower.update();
            com.pedropathing.ivy.Scheduler.execute();
            telemetry.addData("Pose", follower.pose().toString());
            telemetry.update();
        }

        com.pedropathing.ivy.Scheduler.reset();
        Auxiliaries.shutdown();
        follower.stop();
    }
}