package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.auxiliary.Turret;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.Locale;

/**
 * Measures the turret encoder ratio and direction. Aim the turret at a fixed mark, capture the
 * start, rotate the whole robot a known signed angle, then manually re-aim at the same mark.
 */
@Config("Turret Tuner")
@TeleOp(name = "Tuner: Turret Encoder", group = "Test")
public class TurretTuner extends OpMode {
    /** Signed robot rotation for one trial. Positive is counter-clockwise/left, negative is right. */
    public static double KNOWN_ROBOT_ROTATION_DEG = 180.0;
    /** Use the Pinpoint's measured rotation instead of KNOWN_ROBOT_ROTATION_DEG. */
    public static boolean USE_PINPOINT_ROTATION = false;

    private RobotHardware hardware;
    private Turret turret;
    private boolean captured;
    private boolean lastA;
    private boolean lastX;
    private int startTicks;
    private double startHeading;
    private int samples;
    private double ratioSum;
    private double signedEvidence;
    private double latestRotation;
    private int latestTicks;
    private String warning = "";

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hardware = new RobotHardware(hardwareMap);
        turret = new Turret(hardware);
    }

    @Override
    public void loop() {
        if (hardware.pinpoint != null) hardware.pinpoint.update();

        // The tuner never enables hold: the operator must align the turret visually.
        turret.update(gamepad1.dpad_left, gamepad1.dpad_right, false);

        boolean aPressed = gamepad1.a && !lastA;
        boolean xPressed = gamepad1.x && !lastX;
        lastA = gamepad1.a;
        lastX = gamepad1.x;

        if (xPressed) clearResults();
        if (aPressed) {
            if (!captured) captureStart();
            else finishTrial();
        }
        showTelemetry();
    }

    private void captureStart() {
        warning = "";
        startTicks = turret.getEncoderTicks();
        startHeading = headingDeg();
        captured = true;
    }

    private void finishTrial() {
        latestTicks = turret.getEncoderTicks() - startTicks;
        double pinpointRotation = normalizeDeg(headingDeg() - startHeading);
        latestRotation = USE_PINPOINT_ROTATION ? pinpointRotation : KNOWN_ROBOT_ROTATION_DEG;
        captured = false;

        if (Math.abs(latestRotation) < 1.0) {
            warning = "Rotation is too small. Set a nonzero known angle (or check Pinpoint).";
            return;
        }
        if (Math.abs(latestTicks) < 10) {
            warning = "Encoder changed less than 10 ticks. Check its name/wiring and try again.";
            return;
        }

        // Re-aiming at the same field mark means turret rotation = -robot rotation.
        double ratio = Math.abs(latestTicks) * 360.0
                / (TurretConfig.ENCODER_TICKS_PER_REV * Math.abs(latestRotation));
        ratioSum += ratio;
        // A positive corrected encoder angle must have the sign of -robot rotation.
        signedEvidence += Math.signum(latestTicks * -latestRotation);
        samples++;
        warning = "Saved sample " + samples + ". Repeat in both directions for best accuracy.";
    }

    private void clearResults() {
        captured = false;
        samples = 0;
        ratioSum = 0.0;
        signedEvidence = 0.0;
        latestRotation = 0.0;
        latestTicks = 0;
        warning = "Results cleared.";
    }

    private void showTelemetry() {
        telemetry.addLine("TURRET ENCODER TUNER");
        telemetry.addLine("1. Aim turret at a distant fixed mark.");
        telemetry.addLine("2. Press A to capture the start.");
        telemetry.addLine("3. Rotate robot by the configured signed angle (+ left, - right).");
        telemetry.addLine("4. D-pad left/right: re-aim turret at the SAME mark.");
        telemetry.addLine("5. Press A again to save the sample. X clears all samples.");
        telemetry.addLine();
        telemetry.addData("State", captured ? "ROTATE + RE-AIM, then press A" : "AIM, then press A");
        telemetry.addData("Known rotation", "%+.2f deg%s", KNOWN_ROBOT_ROTATION_DEG,
                USE_PINPOINT_ROTATION ? " (Pinpoint override ON)" : "");
        telemetry.addData("Current encoder", turret.getEncoderTicks());
        telemetry.addData("Current Pinpoint heading", "%+.2f deg", headingDeg());
        if (captured) {
            telemetry.addData("Change since capture", "%+d ticks / %+.2f deg Pinpoint",
                    turret.getEncoderTicks() - startTicks, normalizeDeg(headingDeg() - startHeading));
        }
        telemetry.addData("Last accepted trial", "%+d ticks / %+.2f deg", latestTicks, latestRotation);
        telemetry.addData("Good samples", samples);
        if (!warning.isEmpty()) telemetry.addLine("NOTE: " + warning);

        if (samples > 0) {
            double ratio = ratioSum / samples;
            boolean reversed = signedEvidence < 0.0;
            telemetry.addLine();
            telemetry.addLine("COPY THESE INTO TurretConfig.java:");
            telemetry.addLine(String.format(Locale.US,
                    "public static double ENCODER_REVS_PER_TURRET_REV = %.8f;", ratio));
            telemetry.addLine("public static boolean ENCODER_REVERSED = " + reversed + ";");
            telemetry.addLine("Then test hold slowly; if it runs away, stop and recheck direction.");
        }
        if (hardware.turretEncoder == null) telemetry.addLine("ERROR: no turret encoder configured.");
        if (USE_PINPOINT_ROTATION && hardware.pinpoint == null)
            telemetry.addLine("ERROR: Pinpoint rotation selected, but no Pinpoint is configured.");
        telemetry.update();
    }

    private double headingDeg() {
        if (hardware.pinpoint == null) return 0.0;
        return hardware.pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
    }

    private static double normalizeDeg(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}