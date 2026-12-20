package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.HardwareNames;

// all the hardware. anything missing from the config is null and shows up in missingDevices()
// drive motors and pinpoint are set up in pedro/Constants.java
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
    // through bore plugged into the back_left port, uses the back_left motor if the name isnt found
    public final DcMotorEx turretEncoder;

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

        configureMotor(frontLeft, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(frontRight, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(backLeft, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(backRight, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(intakeStage1, DcMotor.ZeroPowerBehavior.BRAKE);
        configureMotor(intakeStage2, DcMotor.ZeroPowerBehavior.BRAKE);
        // shooter speed control is done in Shooter.java so both motors always get the same power
        configureMotor(shooterLeft, DcMotor.ZeroPowerBehavior.FLOAT);
        configureMotor(shooterRight, DcMotor.ZeroPowerBehavior.FLOAT);

        enablePwm(flowerServoLeft);
        enablePwm(flowerServoRight);
        enablePwm(blockerServo);
        enablePwm(turretServoLeft);
        enablePwm(turretServoRight);
    }

    private static void configureMotor(DcMotorEx motor, DcMotor.ZeroPowerBehavior zeroPower) {
        if (motor == null) return;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(zeroPower);
    }

    private static void configureVelocityMotor(DcMotorEx motor, DcMotor.ZeroPowerBehavior zeroPower) {
        if (motor == null) return;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(zeroPower);
    }

    // turn the servo signal back on in case a past run turned it off
    private static void enablePwm(Object servo) {
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    // fine to call every loop so dashboard changes show up live
    public static void setReversed(DcMotorEx motor, boolean reversed) {
        if (motor != null) {
            motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
    }

    // config names that werent found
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
        return sb.toString();
    }

    private static void check(StringBuilder sb, Object device, String name) {
        if (device != null) return;
        if (sb.length() > 0) sb.append(", ");
        sb.append(name);
    }
}
