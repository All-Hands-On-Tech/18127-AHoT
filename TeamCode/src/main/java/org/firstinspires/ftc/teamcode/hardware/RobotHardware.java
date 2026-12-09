package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.PinpointSetup;

/**
 * Hardware devices used by TeleOp. A device whose name is not in the robot
 * configuration is left null and listed by missingDevices().
 * Motor directions are not set here; each mechanism applies its own from Dashboard every loop.
 */
public class RobotHardware {
    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;
    public final DcMotorEx intakeStage1;
    public final DcMotorEx intakeStage2;
    public final DcMotorEx shooterLeft;
    public final DcMotorEx shooterRight;
    public final CRServo turretServoLeft;
    public final CRServo turretServoRight;
    public final Servo flowerServoLeft;
    public final Servo flowerServoRight;
    public final Servo blockerServo;
    /** Through Bore encoder on the back_left port. Falls back to the back_left motor object if not found by name. */
    public final DcMotorEx turretEncoder;
    public final GoBildaPinpointDriver pinpoint;

    public RobotHardware(HardwareMap map) {
        frontLeft = map.tryGet(DcMotorEx.class, HardwareNames.DRIVE_FRONT_LEFT);
        frontRight = map.tryGet(DcMotorEx.class, HardwareNames.DRIVE_FRONT_RIGHT);
        backLeft = map.tryGet(DcMotorEx.class, HardwareNames.DRIVE_BACK_LEFT);
        backRight = map.tryGet(DcMotorEx.class, HardwareNames.DRIVE_BACK_RIGHT);
        intakeStage1 = map.tryGet(DcMotorEx.class, HardwareNames.INTAKE_STAGE_1);
        intakeStage2 = map.tryGet(DcMotorEx.class, HardwareNames.INTAKE_STAGE_2);
        shooterLeft = map.tryGet(DcMotorEx.class, HardwareNames.SHOOTER_LEFT);
        shooterRight = map.tryGet(DcMotorEx.class, HardwareNames.SHOOTER_RIGHT);
        turretServoLeft = map.tryGet(CRServo.class, HardwareNames.TURRET_SERVO_LEFT);
        turretServoRight = map.tryGet(CRServo.class, HardwareNames.TURRET_SERVO_RIGHT);
        flowerServoLeft = map.tryGet(Servo.class, HardwareNames.FLOWER_SERVO_LEFT);
        flowerServoRight = map.tryGet(Servo.class, HardwareNames.FLOWER_SERVO_RIGHT);
        blockerServo = map.tryGet(Servo.class, HardwareNames.BLOCKER_SERVO);
        DcMotorEx encoder = map.tryGet(DcMotorEx.class, HardwareNames.TURRET_ENCODER);
        turretEncoder = encoder != null ? encoder : backLeft;
        pinpoint = map.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
        if (pinpoint != null) configurePinpoint(pinpoint);

        configureMotor(frontLeft, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(frontRight, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(backLeft, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(backRight, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(intakeStage1, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(intakeStage2, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(shooterLeft, DcMotor.ZeroPowerBehavior.FLOAT);
        configureMotor(shooterRight, DcMotor.ZeroPowerBehavior.FLOAT);

        enablePwm(flowerServoLeft);
        enablePwm(flowerServoRight);
        enablePwm(blockerServo);
        enablePwm(turretServoLeft);
        enablePwm(turretServoRight);
    }

    /** Same setup as pedro/Constants.java. The robot must sit still during init while the IMU recalibrates. */
    private static void configurePinpoint(GoBildaPinpointDriver pinpoint) {
        pinpoint.setOffsets(PinpointSetup.X_POD_OFFSET_IN, PinpointSetup.Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                PinpointSetup.X_POD_REVERSED
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                PinpointSetup.Y_POD_REVERSED
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
    }

    private static void configureMotor(DcMotorEx motor, DcMotor.ZeroPowerBehavior zeroPower) {
        if (motor == null) return;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(zeroPower);
    }

    /** Makes sure a servo's signal is switched on (an earlier run may have left it off). */
    private static void enablePwm(Object servo) {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    /** Sets a motor's direction. Cheap enough to call every loop so Dashboard changes apply live. */
    public static void setReversed(DcMotorEx motor, boolean reversed) {
        if (motor != null) {
            motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
    }

    /** Names that were not found in the robot configuration. */
    public String missingDevices() {
        StringBuilder sb = new StringBuilder();
        check(sb, frontLeft, HardwareNames.DRIVE_FRONT_LEFT);
        check(sb, frontRight, HardwareNames.DRIVE_FRONT_RIGHT);
        check(sb, backLeft, HardwareNames.DRIVE_BACK_LEFT);
        check(sb, backRight, HardwareNames.DRIVE_BACK_RIGHT);
        check(sb, intakeStage1, HardwareNames.INTAKE_STAGE_1);
        check(sb, intakeStage2, HardwareNames.INTAKE_STAGE_2);
        check(sb, shooterLeft, HardwareNames.SHOOTER_LEFT);
        check(sb, shooterRight, HardwareNames.SHOOTER_RIGHT);
        check(sb, turretServoLeft, HardwareNames.TURRET_SERVO_LEFT);
        check(sb, turretServoRight, HardwareNames.TURRET_SERVO_RIGHT);
        check(sb, flowerServoLeft, HardwareNames.FLOWER_SERVO_LEFT);
        check(sb, flowerServoRight, HardwareNames.FLOWER_SERVO_RIGHT);
        check(sb, blockerServo, HardwareNames.BLOCKER_SERVO);
        check(sb, pinpoint, HardwareNames.PINPOINT);
        return sb.toString();
    }

    private static void check(StringBuilder sb, Object device, String name) {
        if (device != null) return;
        if (sb.length() > 0) sb.append(", ");
        sb.append(name);
    }
}
