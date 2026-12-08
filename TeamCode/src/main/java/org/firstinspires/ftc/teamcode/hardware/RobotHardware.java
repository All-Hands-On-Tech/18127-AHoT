package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/** Hardware devices used by TeleOp. */
public class RobotHardware {
    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;
    public final DcMotorEx intakePrimary;
    public final DcMotorEx intakeSecondary;
    public final DcMotorEx shooterLeft;
    public final DcMotorEx shooterRight;
    public final CRServo turretServoLeft;
    public final CRServo turretServoRight;
    public final DcMotorEx turretEncoder;
    public final Servo flowerServoLeft;
    public final Servo flowerServoRight;
    public final Servo blockerServoLeft;
    public final Servo blockerServoRight;

    public RobotHardware(HardwareMap map) {
        frontLeft = map.tryGet(DcMotorEx.class, RobotConstants.FRONT_LEFT);
        frontRight = map.tryGet(DcMotorEx.class, RobotConstants.FRONT_RIGHT);
        backLeft = map.tryGet(DcMotorEx.class, RobotConstants.BACK_LEFT);
        backRight = map.tryGet(DcMotorEx.class, RobotConstants.BACK_RIGHT);
        intakePrimary = map.tryGet(DcMotorEx.class, RobotConstants.INTAKE_PRIMARY);
        intakeSecondary = map.tryGet(DcMotorEx.class, RobotConstants.INTAKE_SECONDARY);
        shooterLeft = map.tryGet(DcMotorEx.class, RobotConstants.SHOOTER_LEFT);
        shooterRight = map.tryGet(DcMotorEx.class, RobotConstants.SHOOTER_RIGHT);
        turretServoLeft = map.tryGet(CRServo.class, RobotConstants.TURRET_SERVO_LEFT);
        turretServoRight = map.tryGet(CRServo.class, RobotConstants.TURRET_SERVO_RIGHT);
        turretEncoder = map.tryGet(DcMotorEx.class, RobotConstants.TURRET_ENCODER);
        flowerServoLeft = map.tryGet(Servo.class, RobotConstants.FLOWER_SERVO_LEFT);
        flowerServoRight = map.tryGet(Servo.class, RobotConstants.FLOWER_SERVO_RIGHT);
        blockerServoLeft = map.tryGet(Servo.class, RobotConstants.BLOCKER_SERVO_LEFT);
        blockerServoRight = map.tryGet(Servo.class, RobotConstants.BLOCKER_SERVO_RIGHT);

        configureDrive(frontLeft, RobotConstants.FRONT_LEFT_REVERSED);
        configureDrive(frontRight, RobotConstants.FRONT_RIGHT_REVERSED);
        configureDrive(backLeft, RobotConstants.BACK_LEFT_REVERSED);
        configureDrive(backRight, RobotConstants.BACK_RIGHT_REVERSED);
        configureIntake(intakePrimary, false);
        configureIntake(intakeSecondary, RobotConstants.INTAKE_SECONDARY_REVERSED);
        configureShooter(shooterLeft, false);
        configureShooter(shooterRight, RobotConstants.SHOOTER_RIGHT_REVERSED);

        if (turretEncoder != null) {
            turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private static void configureIntake(DcMotorEx motor, boolean reversed) {
        if (motor == null) return;
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private static void configureDrive(DcMotorEx motor, boolean reversed) {
        if (motor == null) return;
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private static void configureShooter(DcMotorEx motor, boolean reversed) {
        if (motor == null) return;
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Names that were not found in the robot configuration. */
    public String missingDevices() {
        StringBuilder sb = new StringBuilder();
        check(sb, frontLeft, RobotConstants.FRONT_LEFT);
        check(sb, frontRight, RobotConstants.FRONT_RIGHT);
        check(sb, backLeft, RobotConstants.BACK_LEFT);
        check(sb, backRight, RobotConstants.BACK_RIGHT);
        check(sb, intakePrimary, RobotConstants.INTAKE_PRIMARY);
        check(sb, intakeSecondary, RobotConstants.INTAKE_SECONDARY);
        check(sb, shooterLeft, RobotConstants.SHOOTER_LEFT);
        check(sb, shooterRight, RobotConstants.SHOOTER_RIGHT);
        check(sb, turretServoLeft, RobotConstants.TURRET_SERVO_LEFT);
        check(sb, turretServoRight, RobotConstants.TURRET_SERVO_RIGHT);
        check(sb, turretEncoder, RobotConstants.TURRET_ENCODER);
        check(sb, flowerServoLeft, RobotConstants.FLOWER_SERVO_LEFT);
        check(sb, flowerServoRight, RobotConstants.FLOWER_SERVO_RIGHT);
        check(sb, blockerServoLeft, RobotConstants.BLOCKER_SERVO_LEFT);
        check(sb, blockerServoRight, RobotConstants.BLOCKER_SERVO_RIGHT);
        return sb.toString();
    }

    private static void check(StringBuilder sb, Object device, String name) {
        if (device != null) return;
        if (sb.length() > 0) sb.append(", ");
        sb.append(name);
    }

    public void stopMechanisms() {
        stop(frontLeft);
        stop(frontRight);
        stop(backLeft);
        stop(backRight);
        stop(intakePrimary);
        stop(intakeSecondary);
        stop(shooterLeft);
        stop(shooterRight);
        if (turretServoLeft != null) turretServoLeft.setPower(0.0);
        if (turretServoRight != null) turretServoRight.setPower(0.0);
    }

    private static void stop(DcMotorEx motor) {
        if (motor != null) motor.setPower(0.0);
    }
}
