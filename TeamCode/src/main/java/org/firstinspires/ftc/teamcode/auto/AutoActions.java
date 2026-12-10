package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.auxiliary.Blocker;
import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/** Shared mechanism commands used by every auto state machine. */
public class AutoActions {
    private final Intake intake;
    private final Shooter shooter;
    private final Turret turret;
    private final FlowerMech flower;
    private final Blocker blocker;

    public AutoActions(RobotHardware hardware) {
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

    public void turretHold() { turret.update(false, false, true); }
    public void turretOff() { turret.update(false, false, false); }

    public void flowerDown() { flower.update(true, false); }
    public void flowerUp() { flower.update(false, true); }

    public void blockerUp() {
        if (!blocker.isUp()) blocker.update(true);
    }

    public void blockerDown() {
        if (blocker.isUp()) blocker.update(true);
    }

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
