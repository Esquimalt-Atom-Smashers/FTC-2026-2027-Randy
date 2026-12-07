package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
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
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Robot {
    HardwareMap hwMap;
    Telemetry telemetry;
    Gamepad gamepad;

    public final GoBildaPinpointDriver odo;

    public final MecanumDrive mecanumDrive;

    public final DcMotor intake;

    public final DcMotor transfer;
    public final DcMotor kicker;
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

        transfer = hwMap.dcMotor.get("transfer");
        kicker = hwMap.dcMotor.get("kicker");

        flywheel = (DcMotorEx) hwMap.dcMotor.get("shooter");
        flywheel.setVelocityPIDFCoefficients(flywheelP, flywheelI, flywheelD, flywheelF);

        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");
        odo.setOffsets(-185.0, -120.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        odo.resetPosAndIMU();
        Pose2D startingPosition = new Pose2D(DistanceUnit.INCH, -12,-62, AngleUnit.RADIANS, 0);
        odo.setPosition(startingPosition);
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
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case OUTTAKING:
                intake.setPower(OUTTAKING_POWER);
                transfer.setPower(TRANSFER_OUT_POWER);
                break;
            case IDLE:
            default:
                intake.setPower(INTAKE_IDLE_POWER);
                transfer.setPower(TRANSFER_IDLE_POWER);
                break;
        }
    }

    public void handleShooter() {
        switch (shooterStates) {
            case SHOOTING:
                flywheel.setVelocity(getFlywheelTargetRPM());
                kicker.setPower(KICKER_POWER_SHOOTING);
                transfer.setPower(TRANSFER_IN_POWER);
            case CHARGING_WITH_KICKER:
                flywheel.setVelocity(getFlywheelTargetRPM());
                kicker.setPower(KICKER_POWER_SHOOTING);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case CHARGING:
                flywheel.setVelocity(getFlywheelTargetRPM());
                kicker.setPower(KICKER_POWER_IDLE);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case REVERSING:
                kicker.setPower(KICKER_POWER_REVERSE);
                transfer.setPower(TRANSFER_OUT_POWER);
                break;
            case IDLE:
            default:
                kicker.setPower(KICKER_POWER_IDLE);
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
