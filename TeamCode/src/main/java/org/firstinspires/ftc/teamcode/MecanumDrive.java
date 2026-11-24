package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.teamcode.Constants.kDefaultSpeed;
import static org.firstinspires.ftc.teamcode.Constants.kSlowMode;
import static org.firstinspires.ftc.teamcode.Constants.kZeroPowerBehavior;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumDrive {
    DcMotor frontLeftMotor;
    DcMotor backLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backRightMotor;

    MecanumDrive(DcMotor frontLeftMotor, DcMotor backLeftMotor, DcMotor frontRightMotor, DcMotor backRightMotor) {
        this.frontLeftMotor = frontLeftMotor;
        this.backLeftMotor = backLeftMotor;
        this.frontRightMotor = frontRightMotor;
        this.backRightMotor = backRightMotor;

        frontLeftMotor.setZeroPowerBehavior(kZeroPowerBehavior);
        backLeftMotor.setZeroPowerBehavior(kZeroPowerBehavior);
        frontRightMotor.setZeroPowerBehavior(kZeroPowerBehavior);
        backRightMotor.setZeroPowerBehavior(kZeroPowerBehavior);

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public static double calculateSpeedMultiplier(boolean slowMode, double slowModeSpeed, double defaultSpeed) {
        return slowModeSpeed ? slowModeSpeed : defaultSpeed;
    }

    public void driveFieldCentric(IMU imu) {
        driveFieldCentric(imu, 1.0);
    }

    public void driveFieldCentric(IMU imu, double speed) {
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        if (gamepad1.options || gamepad1.back) {
            imu.resetYaw();
        }

        // Rotate the translation vector by -heading
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX *= 1.1; // counteract imperfect strafing

        // Normalize so no wheel exceeds 1.0 and ratios are preserved
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        frontLeftMotor.setPower(frontLeftPower * speed);
        backLeftMotor.setPower(backLeftPower * speed);
        frontRightMotor.setPower(frontRightPower * speed);
        backRightMotor.setPower(backRightPower * speed);
    }

    // TODO: add robot centric drive
}
