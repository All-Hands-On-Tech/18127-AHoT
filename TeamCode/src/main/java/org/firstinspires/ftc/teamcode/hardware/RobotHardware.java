package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/** Mechanism devices only. The drivetrain belongs to Pedro (see pedro/Constants.java). */
public class RobotHardware {
    public final DcMotorEx intakePrimary;
    public final DcMotorEx intakeSecondary;
    public final DcMotorEx shooterLeft;
    public final DcMotorEx shooterRight;
    public final CRServo turretServoLeft;
    public final CRServo turretServoRight;
    public final DcMotorEx turretEncoder;
    public final CRServo flowerServoLeft;
    public final CRServo flowerServoRight;

    public RobotHardware(HardwareMap map) {
        intakePrimary = map.tryGet(DcMotorEx.class, RobotConstants.INTAKE_PRIMARY);
        intakeSecondary = map.tryGet(DcMotorEx.class, RobotConstants.INTAKE_SECONDARY);
        shooterLeft = map.tryGet(DcMotorEx.class, RobotConstants.SHOOTER_LEFT);
        shooterRight = map.tryGet(DcMotorEx.class, RobotConstants.SHOOTER_RIGHT);
        turretServoLeft = map.tryGet(CRServo.class, RobotConstants.TURRET_SERVO_LEFT);
        turretServoRight = map.tryGet(CRServo.class, RobotConstants.TURRET_SERVO_RIGHT);
        turretEncoder = map.tryGet(DcMotorEx.class, RobotConstants.TURRET_ENCODER);
        flowerServoLeft = map.tryGet(CRServo.class, RobotConstants.FLOWER_SERVO_LEFT);
        flowerServoRight = map.tryGet(CRServo.class, RobotConstants.FLOWER_SERVO_RIGHT);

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

    private static void configureShooter(DcMotorEx motor, boolean reversed) {
        if (motor == null) return;
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Names that were not found in the robot configuration. */
    public String missingDevices() {
        StringBuilder sb = new StringBuilder();
        check(sb, intakePrimary, RobotConstants.INTAKE_PRIMARY);
        check(sb, intakeSecondary, RobotConstants.INTAKE_SECONDARY);
        check(sb, shooterLeft, RobotConstants.SHOOTER_LEFT);
        check(sb, shooterRight, RobotConstants.SHOOTER_RIGHT);
        check(sb, turretServoLeft, RobotConstants.TURRET_SERVO_LEFT);
        check(sb, turretServoRight, RobotConstants.TURRET_SERVO_RIGHT);
        check(sb, turretEncoder, RobotConstants.TURRET_ENCODER);
        check(sb, flowerServoLeft, RobotConstants.FLOWER_SERVO_LEFT);
        check(sb, flowerServoRight, RobotConstants.FLOWER_SERVO_RIGHT);
        return sb.toString();
    }

    private static void check(StringBuilder sb, Object device, String name) {
        if (device != null) return;
        if (sb.length() > 0) sb.append(", ");
        sb.append(name);
    }

    public void stopMechanisms() {
        stop(intakePrimary);
        stop(intakeSecondary);
        stop(shooterLeft);
        stop(shooterRight);
        if (turretServoLeft != null) turretServoLeft.setPower(0.0);
        if (turretServoRight != null) turretServoRight.setPower(0.0);
        if (flowerServoLeft != null) flowerServoLeft.setPower(0.0);
        if (flowerServoRight != null) flowerServoRight.setPower(0.0);
    }

    private static void stop(DcMotorEx motor) {
        if (motor != null) motor.setPower(0.0);
    }
}
