package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

// two intake stages that can run separately
//KHAI STENZEL NOTE TO READER: I WENT IN AND ADDED A "STAGE 3" that runs at the same power as stage 2
//VERIFY THAT "hardware.shooterRight" is the correct hardware
public class Intake {
    private final DcMotorEx stage1;
    private final DcMotorEx stage2;
    private final DcMotorEx stage3;
    private double stage1Power;
    private double stage2Power;
    private double stage3Power;

    public Intake(RobotHardware hardware) {
        stage1 = hardware.intakeStage1;
        stage2 = hardware.intakeStage2;
        stage3 = hardware.shooterRight;
    }

    // both stages, -1 to 1, positive pulls in
    public void update(double command) {
        update(command, command);
    }

    // each stage separately, -1 to 1, positive pulls in
    public void update(double stage1Command, double stage2Command) {
        update(stage1Command, stage2Command, false);
    }

    // slows the intake down while the shooter is on
    public void update(double stage1Command, double stage2Command, boolean shooterOn) {
        stage1Command = Range.clip(stage1Command, -1.0, 1.0);
        stage2Command = Range.clip(stage2Command, -1.0, 1.0);
        RobotHardware.setReversed(stage1, IntakeConfig.STAGE_1_REVERSED);
        RobotHardware.setReversed(stage2, IntakeConfig.STAGE_2_REVERSED);
        RobotHardware.setReversed(stage3, IntakeConfig.STAGE_2_REVERSED);

        double scale = shooterOn ? Range.clip(IntakeConfig.SHOOTER_INTAKE_SCALE, 0.0, 1.0) : 1.0;
        stage1Power = stage1Command * IntakeConfig.STAGE_1_POWER * (stage1Command > 0.0 ? scale : 1.0);
        stage2Power = stage2Command * IntakeConfig.STAGE_2_POWER * (stage2Command > 0.0 ? scale : 1.0);
        stage3Power = stage2Power;
        if (stage1 != null) stage1.setPower(Range.clip(stage1Power, -1.0, 1.0));
        if (stage2 != null) stage2.setPower(Range.clip(stage2Power, -1.0, 1.0));
        if (stage3 != null) stage3.setPower(Range.clip(stage3Power, -1.0, 1.0));
    }

    public double getStage1Power() { return stage1Power; }
    public double getStage2Power() { return stage2Power; }
    public double getStage3Power() { return stage3Power; }

    public void stop() {
        update(0.0);
    }
}
