package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.auto.paths.Mirror;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// base for every auto. write the steps in runAuto() top to bottom, like:
//   drive(paths.path1());
//   intakeIn();
//   waitSeconds(1);
// drive() and waitSeconds() wait until they're done before the next line runs
public abstract class AutoBase extends LinearOpMode {
    protected Follower follower;
    private AutoActions aux;
    private String step = "starting";

    // red autos return RED, the blue versions override this with BLUE
    protected Alliance alliance() { return Alliance.RED; }

    protected boolean isBlue() { return alliance() == Alliance.BLUE; }

    // return the pasted paths object (new UpPaths(), etc)
    protected abstract Object paths();

    protected abstract void runAuto();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        RobotHardware hardware = new RobotHardware(hardwareMap);
        follower = Constants.create(hardwareMap);
        aux = new AutoActions(hardware, follower, alliance());

        Object paths = paths();
        if (isBlue()) Mirror.flipAll(paths);
        Pose start = Mirror.start(paths);
        follower.setPose(start);
        OpModeStorage.alliance = alliance();

        while (opModeInInit()) {
            follower.update();
            telemetry.addData("Alliance", alliance());
            telemetry.addData("Start pose", start);
            telemetry.update();
        }

        if (opModeIsActive()) runAuto();

        // save the pose so teleop knows where the robot is
        OpModeStorage.saveEndPose(follower.pose());
        aux.stop();
    }

    // drive a path and wait until it's done
    protected void drive(Path path) {
        step = "driving";
        follower.follow(path);
        while (opModeIsActive() && !follower.atParametricEnd()) tick();
    }

    // wait while still updating the turret and shooter
    protected void waitSeconds(double seconds) {
        step = "waiting " + seconds + "s";
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) tick();
    }

    // runs every loop while driving or waiting
    private void tick() {
        follower.update();
        aux.update();
        telemetry.addData("Step", step);
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    // mechanism commands
    protected void intakeIn() { aux.intakeIn(); }
    protected void intakeOut() { aux.intakeOut(); }
    protected void intakeOff() { aux.intakeOff(); }

    // spin up the shooter for spinupSeconds, then open the blocker and run both
    // intake stages for feedSeconds, then turn it all off
    // example: shoot(1.0, 1.5);
    protected void shoot(double spinupSeconds, double feedSeconds) {
        aux.shooterOn();
        waitSeconds(spinupSeconds);

        aux.blockerUp();
        aux.intakeIn();
        waitSeconds(feedSeconds);

        aux.intakeOff();
        aux.blockerDown();
        aux.shooterOff();
    }
    protected void flowerDown() { aux.flowerDown(); }
    protected void flowerUp() { aux.flowerUp(); }
    protected void blockerOpen() { aux.blockerUp(); }
    protected void blockerClose() { aux.blockerDown(); }
}
