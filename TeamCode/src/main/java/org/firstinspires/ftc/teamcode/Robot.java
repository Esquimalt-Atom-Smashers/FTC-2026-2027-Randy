package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.*;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Robot {
    HardwareMap hwMap;
    Telemetry telemetry;
    Gamepad gamepad;

    public final IMU imu;

    public final MecanumDrive mecanumDrive;

    public final DcMotor intake;
    public final CRServo intakeHelperLeft;
    public final CRServo intakeHelperRight;

    public final DcMotor transfer;
    public final DcMotor kicker;
    public final Servo blocker;

    public final DcMotorEx flywheel;

    public IntakeStates intakeState = IntakeStates.IDLE;
    public ShooterStates shooterStates = ShooterStates.IDLE;

    private double flywheelTargetRPM = DEFAULT_FLYWHEEL_TARGET_RPM;

    Robot(HardwareMap hardwareMap, Telemetry telemetry, Gamepad gamepad) {
        this.hwMap = hardwareMap;
        this.telemetry = telemetry;
        this.gamepad = gamepad;

        mecanumDrive = new MecanumDrive(
                hwMap.dcMotor.get("frontLeftMotor"),
                hwMap.dcMotor.get("backLeftMotor"),
                hwMap.dcMotor.get("frontRightMotor"),
                hwMap.dcMotor.get("backRightMotor"),
                gamepad
        );

        intake = hwMap.dcMotor.get("intake");
        intakeHelperLeft = hwMap.crservo.get("intakeHelperLeft");
        intakeHelperRight = hwMap.crservo.get("intakeHelperRight");

        transfer = hwMap.dcMotor.get("transfer");
        kicker = hwMap.dcMotor.get("kicker");
        blocker = hwMap.servo.get("blocker");

        flywheel = (DcMotorEx) hwMap.dcMotor.get("flywheel");
        flywheel.setVelocityPIDFCoefficients(flywheelP, flywheelI, flywheelD, flywheelF);

        imu = hwMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
    }

    public void fullMotorReverse() {
        intakeState = IntakeStates.OUTTAKING;
        shooterStates = ShooterStates.REVERSING;
    }

    public void setIntakeState(IntakeStates state) {
        intakeState = state;
    }

    public void setShooterState(ShooterStates state) {
        shooterStates = state;
    }

    // Update the intake and its helper motors power based on the current intake state
    public void handleIntake() {
        switch (intakeState) {
            case INTAKING:
                intake.setPower(INTAKING_POWER);
                intakeHelperRight.setPower(-INTAKING_POWER);
                intakeHelperLeft.setPower(INTAKING_POWER);
                break;
            case OUTTAKING:
                intake.setPower(-INTAKING_POWER);
                intakeHelperRight.setPower(INTAKING_POWER);
                intakeHelperLeft.setPower(-INTAKING_POWER);
                break;
            case IDLE:
            default:
                intake.setPower(INTAKE_IDLE_POWER);
                intakeHelperRight.setPower(INTAKE_IDLE_POWER);
                intakeHelperLeft.setPower(INTAKE_IDLE_POWER);
                break;
        }
    }

    public void handleShooter() {
        switch (shooterStates) {
            case SHOOTING:
                flywheel.setVelocity(getFlywheelTargetRPM());
                kicker.setPower(KICKER_POWER_SHOOTING);
                blocker.setPosition(BLOCKER_CLOSED_POSITION);
                transfer.setPower(TRANSFER_IN_POWER);
            case CHARGING_WITH_KICKER:
                flywheel.setVelocity(getFlywheelTargetRPM());
                kicker.setPower(KICKER_POWER_SHOOTING);
                blocker.setPosition(BLOCKER_CLOSED_POSITION);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case CHARGING:
                flywheel.setVelocity(getFlywheelTargetRPM());
                kicker.setPower(KICKER_POWER_IDLE);
                blocker.setPosition(BLOCKER_CLOSED_POSITION);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case REVERSING:
                kicker.setPower(KICKER_POWER_REVERSE);
                blocker.setPosition(BLOCKER_OPEN_POSITION);
                transfer.setPower(TRANSFER_OUT_POWER);
                break;
            case IDLE:
            default:
                kicker.setPower(KICKER_POWER_IDLE);
                blocker.setPosition(BLOCKER_CLOSED_POSITION);
                flywheel.setVelocity(IDLE_FLYWHEEL_TARGET_RPM);
                break;
        }
    }

    public double getRobotHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void setFlywheelTargetRPM(double rpm) {
        flywheelTargetRPM = rpm;
    }

    public double getFlywheelTargetRPM() {
        return flywheelTargetRPM;
    }

    public boolean isFlywheelAtVelocity() {
        return Math.abs(flywheel.getVelocity() - flywheelTargetRPM) <= FLYWHEEL_RPM_TOLERANCE;
    }
}
