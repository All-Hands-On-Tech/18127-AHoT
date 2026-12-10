package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.auxiliary.Blocker;
import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Shared mechanism commands used by every auto state machine. */
public class AutoActions {
    private final Intake intake;
    private final Shooter shooter;
    private final Turret turret;
    private final Follower follower;
    private final FlowerMech flower;
    private final Blocker blocker;

    public AutoActions(RobotHardware hardware, Follower follower) {
        this.follower = follower;
        intake = new Intake(hardware);
        shooter = new Shooter(hardware);
        turret = new Turret(hardware);
        flower = new FlowerMech(hardware);
        blocker = new Blocker(hardware);
    }

    public void intakeIn() { intake.update(1.0); }
    public void intakeOut() { intake.update(-1.0); }
    public void intakeOff() { intake.update(0.0); }

    public void shooterOn() {
        shooter.setEnabled(true);
        shooter.update();
    }

    public void shooterOff() {
        shooter.setEnabled(false);
        shooter.update();
    }

    /** Aims at the closer red hive using Pedro's pose. All the Autos are red. */
    public void turretHold() {
        Pose pose = follower.pose();
        turret.track(pose.x(), pose.y(), pose.heading(), Alliance.RED);
    }

    public void turretOff() { turret.manual(false, false); }

    public void flowerDown() { flower.setDown(true); }
    public void flowerUp() { flower.setDown(false); }

    /** Open the blocker and keep it open until blockerDown(). */
    public void blockerUp() { blocker.setOpen(true); }
    public void blockerDown() { blocker.setOpen(false); }

    public void update() {
        turretHold();
        shooter.update();
    }

    public void stop() {
        intake.stop();
        shooter.stop();
        turret.stop();
        flower.stop();
        blocker.stop();
    }
}
