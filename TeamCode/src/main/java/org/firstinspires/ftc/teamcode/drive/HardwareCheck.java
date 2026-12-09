package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * Runs one configured device at a time so you can see which physical part each
 * name controls. Uses gamepad 1 only.
 *   D-pad up/down: pick a device
 *   Motor or continuous servo: hold A forward, hold B backward
 *   Servo: d-pad right/left +/-0.05, right/left bumper +/-0.01 (shows the number to copy into config)
 */
@TeleOp(name = "Hardware Check", group = "Test")
public class HardwareCheck extends OpMode {
    private static final double TEST_POWER = 0.3;

    private static class Device {
        final String name;
        final HardwareDevice device;
        double position = Double.NaN;

        Device(String name, HardwareDevice device) {
            this.name = name;
            this.device = device;
        }
    }

    private final List<Device> devices = new ArrayList<>();
    private int selected;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastLb, lastRb;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        add(DcMotorEx.class);
        add(CRServo.class);
        add(Servo.class);
    }

    private <T extends HardwareDevice> void add(Class<T> type) {
        for (T device : hardwareMap.getAll(type)) {
            for (String name : hardwareMap.getNamesOf(device)) devices.add(new Device(name, device));
        }
    }

    @Override
    public void loop() {
        if (devices.isEmpty()) {
            telemetry.addLine("No motors or servos in the active robot configuration.");
            telemetry.update();
            return;
        }

        if (gamepad1.dpad_up && !lastUp) select(selected - 1);
        if (gamepad1.dpad_down && !lastDown) select(selected + 1);

        Device d = devices.get(selected);
        String reading = "";
        if (d.device instanceof DcMotorEx) {
            DcMotorEx motor = (DcMotorEx) d.device;
            motor.setPower(heldPower());
            reading = String.format("power %.2f | %.2f A drawn", motor.getPower(), motor.getCurrent(CurrentUnit.AMPS));
        } else if (d.device instanceof CRServo) {
            CRServo servo = (CRServo) d.device;
            servo.setPower(heldPower());
            reading = String.format("power %.2f", servo.getPower());
        } else if (d.device instanceof Servo) {
            double step = 0.0;
            if (gamepad1.dpad_right && !lastRight) step = 0.05;
            if (gamepad1.dpad_left && !lastLeft) step = -0.05;
            if (gamepad1.right_bumper && !lastRb) step = 0.01;
            if (gamepad1.left_bumper && !lastLb) step = -0.01;
            if (step != 0.0) {
                d.position = Double.isNaN(d.position) ? 0.5 : Range.clip(d.position + step, 0.0, 1.0);
                ((Servo) d.device).setPosition(d.position);
            }
            reading = Double.isNaN(d.position) ? "not moved yet (first press goes to 0.50)"
                    : String.format("position %.2f", d.position);
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;

        telemetry.addData("Testing", "%s (%s)", d.name, typeOf(d.device));
        telemetry.addData("Plugged into", d.device.getConnectionInfo());
        telemetry.addData("Reading", reading);
        telemetry.addLine();
        for (int i = 0; i < devices.size(); i++) {
            Device each = devices.get(i);
            telemetry.addLine((i == selected ? "> " : "   ") + each.name + "  [" + typeOf(each.device) + "]  "
                    + each.device.getConnectionInfo());
        }
        telemetry.update();
    }

    private double heldPower() {
        if (gamepad1.a) return TEST_POWER;
        if (gamepad1.b) return -TEST_POWER;
        return 0.0;
    }

    private void select(int index) {
        stopDevice(devices.get(selected));
        selected = (index + devices.size()) % devices.size();
    }

    private static void stopDevice(Device d) {
        if (d.device instanceof DcMotorEx) ((DcMotorEx) d.device).setPower(0.0);
        if (d.device instanceof CRServo) ((CRServo) d.device).setPower(0.0);
    }

    private static String typeOf(HardwareDevice device) {
        if (device instanceof DcMotorEx) return "motor";
        if (device instanceof CRServo) return "continuous servo";
        return "servo";
    }

    @Override
    public void stop() {
        for (Device d : devices) stopDevice(d);
    }
}
