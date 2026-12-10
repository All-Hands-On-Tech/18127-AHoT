package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.auto.AutoRoutine;
import org.firstinspires.ftc.teamcode.auto.autos.RedDownAuto;
import org.firstinspires.ftc.teamcode.auto.autos.RedSideAuto;
import org.firstinspires.ftc.teamcode.auto.autos.RedUpAuto;
import org.firstinspires.ftc.teamcode.config.Alliance;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Red Alliance - Select Auto", group = "Main")
public class RedAllianceAuto extends OpMode {
    private enum AutoChoice {
        RED_UP,
        RED_DOWN,
        RED_SIDE
    }

    private RobotHardware hardware;
    private Follower follower;
    private AutoRoutine routine;
    private AutoChoice choice = AutoChoice.RED_UP;
    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean started;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hardware = new RobotHardware(hardwareMap);
        follower = Constants.create(hardwareMap);
        selectAuto(choice);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_up && !lastDpadUp) {
            choice = previous(choice);
            selectAuto(choice);
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            choice = next(choice);
            selectAuto(choice);
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        follower.update();
        telemetry.addLine("Use gamepad 1 dpad UP/DOWN to select red auto");
        telemetry.addData("Selected", choice.name().replace('_', ' '));
        telemetry.addData("Start pose", routine.getStartPose().toString());
        telemetry.addLine(routine.getStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        started = true;
        follower.setPose(routine.getStartPose());
        routine.start();
    }

    @Override
    public void loop() {
        follower.update();
        routine.update();

        telemetry.addData("Selected", choice.name().replace('_', ' '));
        telemetry.addData("Auto status", routine.getStatus());
        telemetry.addData("Complete", routine.isComplete() ? "YES" : "NO");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (routine != null) routine.stop();
        // TeleOp starts from here, so the turret and hive tracking know where the robot is.
        if (started && follower != null) OpModeStorage.saveEndPose(follower.pose());
        OpModeStorage.alliance = Alliance.RED;
    }

    private void selectAuto(AutoChoice selected) {
        started = false;
        switch (selected) {
            case RED_UP:
                routine = new RedUpAuto();
                break;
            case RED_DOWN:
                routine = new RedDownAuto();
                break;
            case RED_SIDE:
                routine = new RedSideAuto();
                break;
        }
        routine.init(hardware, follower);
    }

    private static AutoChoice previous(AutoChoice choice) {
        switch (choice) {
            case RED_UP: return AutoChoice.RED_SIDE;
            case RED_DOWN: return AutoChoice.RED_UP;
            case RED_SIDE: return AutoChoice.RED_DOWN;
        }
        return AutoChoice.RED_UP;
    }

    private static AutoChoice next(AutoChoice choice) {
        switch (choice) {
            case RED_UP: return AutoChoice.RED_DOWN;
            case RED_DOWN: return AutoChoice.RED_SIDE;
            case RED_SIDE: return AutoChoice.RED_UP;
        }
        return AutoChoice.RED_UP;
    }
}
