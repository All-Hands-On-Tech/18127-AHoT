package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.auxiliary.Blocker;
import org.firstinspires.ftc.teamcode.auxiliary.FlowerMech;
import org.firstinspires.ftc.teamcode.auxiliary.Intake;
import org.firstinspires.ftc.teamcode.auxiliary.Shooter;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// mechanism commands shared by all the autos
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
    public void intakeIn(double power) { intake.update(power); }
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

    // turret isn't used in auto. no power means it stays where it started,
    // so it works like a fixed shooter
    public void turretOff() { turret.manual(false, false); }

    public void flowerDown() { flower.setDown(true); }
    public void flowerUp() { flower.setDown(false); }

    // stays open until blockerDown()
    public void blockerUp() { blocker.setOpen(true); }
    public void blockerDown() { blocker.setOpen(false); }

    public void update() {
        turretOff();
        shooter.update();
        // resend servo positions every loop like teleop does, sending them once wasn't moving the flower
        flower.setDown(flower.isDown());
        blocker.setOpen(blocker.isOpen());
    }

    public void stop() {
        intake.stop();
        shooter.stop();
        turret.stop();
        flower.stop();
        blocker.stop();
    }
}
