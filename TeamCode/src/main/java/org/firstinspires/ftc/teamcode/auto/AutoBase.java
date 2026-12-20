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
// drive(), shoot() and waitSeconds() finish before the next line runs.
// startDrive() and startShoot() start in the background and the next line runs right away,
// so you can do things while moving. waitUntilDone() waits for them to finish.
public abstract class AutoBase extends LinearOpMode {
    protected Follower follower;
    private AutoActions aux;
    private String step = "starting";

    private boolean driving;

    // background shoot
    private boolean shooting;
    private final ElapsedTime shootTimer = new ElapsedTime();
    private double shootSpinup, shootFeed, shootPower;
    private boolean feeding;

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
        aux = new AutoActions(hardware);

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

        if (opModeIsActive()) {
            runAuto();
            waitUntilDone();
        }

        // save the pose so teleop knows where the robot is
        OpModeStorage.saveEndPose(follower.pose());
        aux.stop();
    }

    // driving

    // drive a path and wait until it's done
    protected void drive(Path path) {
        startDrive(path);
        waitForDrive();
    }

    // same but slower. speed is 0 to 1 (0.5 = half speed)
    // example: drive(paths.path3(), 0.4);
    protected void drive(Path path, double speed) {
        startDrive(path, speed);
        waitForDrive();
    }

    // start driving a path and go straight to the next line
    protected void startDrive(Path path) {
        waitForDrive(); // finish any path that's still going first
        step = "driving";
        follower.follow(path);
        driving = true;
    }

    protected void startDrive(Path path, double speed) {
        startDrive(withSpeed(path, speed));
        step = "driving at " + speed;
    }

    // caps the speed for just this path, pedro puts it back to normal when the path ends
    private static Path withSpeed(Path path, double speed) {
        double s = Math.max(0.05, Math.min(1.0, speed));
        double maxInchesPerSec = Constants.foresightConfig.maxAchievableForwardVelocity.get() * s;
        return path.with(Constants.foresightConfig.maxPathSpeed.at(maxInchesPerSec));
    }

    protected void waitForDrive() {
        while (opModeIsActive() && driving) tick();
    }

    // waiting

    // wait while everything else keeps running
    protected void waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) tick();
    }

    // wait for any background drive and shoot to finish
    protected void waitUntilDone() {
        while (opModeIsActive() && (driving || shooting)) tick();
    }

    // shooting

    // spin up for spinupSeconds, then open the blocker and run both intake stages at
    // feedPower for feedSeconds, then turn it all off. waits until it's done
    // example: shoot(1.0, 1.5, 0.6);
    protected void shoot(double spinupSeconds, double feedSeconds, double feedPower) {
        startShoot(spinupSeconds, feedSeconds, feedPower);
        waitForShoot();
    }

    // same as above with the intake at full power
    protected void shoot(double spinupSeconds, double feedSeconds) {
        shoot(spinupSeconds, feedSeconds, 1.0);
    }

    // same as shoot() but goes straight to the next line, so you can drive while it spins up
    protected void startShoot(double spinupSeconds, double feedSeconds, double feedPower) {
        waitForShoot(); // finish any shot that's still going first
        shootSpinup = spinupSeconds;
        shootFeed = feedSeconds;
        shootPower = feedPower;
        feeding = false;
        shooting = true;
        shootTimer.reset();
        aux.shooterOn();
    }

    protected void startShoot(double spinupSeconds, double feedSeconds) {
        startShoot(spinupSeconds, feedSeconds, 1.0);
    }

    protected void waitForShoot() {
        while (opModeIsActive() && shooting) tick();
    }

    private void updateShoot() {
        if (!shooting) return;
        double t = shootTimer.seconds();
        if (!feeding && t >= shootSpinup) {
            feeding = true;
            aux.blockerUp();
            aux.intakeIn(shootPower);
        }
        if (feeding && t >= shootSpinup + shootFeed) {
            aux.intakeOff();
            aux.blockerDown();
            aux.shooterOff();
            shooting = false;
        }
    }

    // runs every loop while anything is waiting
    private void tick() {
        follower.update();
        if (driving && follower.atParametricEnd()) driving = false;
        updateShoot();
        aux.update();
        telemetry.addData("Step", driving ? step : "stopped");
        telemetry.addData("Shooting", shooting ? (feeding ? "feeding" : "spinning up") : "no");
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    // mechanism commands, these happen instantly
    protected void intakeIn() { aux.intakeIn(); }
    protected void intakeIn(double power) { aux.intakeIn(power); }
    protected void intakeOut() { aux.intakeOut(); }
    protected void intakeOff() { aux.intakeOff(); }
    protected void flowerDown() { aux.flowerDown(); }
    protected void flowerUp() { aux.flowerUp(); }
    protected void blockerOpen() { aux.blockerUp(); }
    protected void blockerClose() { aux.blockerDown(); }
}
