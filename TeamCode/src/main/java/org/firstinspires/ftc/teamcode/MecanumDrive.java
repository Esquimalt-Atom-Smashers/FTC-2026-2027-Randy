package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.hardware.Gamepad;

public class MecanumDrive {
    DcMotor frontLeftMotor;
    DcMotor backLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backRightMotor;



    MecanumDrive(DcMotor frontLeftMotor, DcMotor backLeftMotor,
                 DcMotor frontRightMotor, DcMotor backRightMotor) {
        this.frontLeftMotor = frontLeftMotor;
        this.backLeftMotor = backLeftMotor;
        this.frontRightMotor = frontRightMotor;
        this.backRightMotor = backRightMotor;

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void driveFieldCentric(double botHeading, boolean slowMode, double y, double x, double rotation) {
        double speedMultiplier = slowMode ? SLOW_MODE_DRIVE_SPEED : DEFAULT_DRIVE_SPEED;

       // double turretAngle = (turret.getPosition()/TICKS_PER_REV)*360;


        // Rotate the translation vector by -heading
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        // rotX *= 1.1; // counteract imperfect strafing

        // Normalize so no wheel exceeds 1.0 and ratios are preserved
        double denominator     = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rotation), 1);
        double frontLeftPower  = (rotY + rotX + rotation) / denominator;
        double backLeftPower   = (rotY - rotX + rotation) / denominator;
        double frontRightPower = (rotY - rotX - rotation) / denominator;
        double backRightPower  = (rotY + rotX - rotation) / denominator;

        frontLeftMotor.setPower(frontLeftPower * speedMultiplier);
        backLeftMotor.setPower(backLeftPower * speedMultiplier);
        frontRightMotor.setPower(frontRightPower * speedMultiplier);
        backRightMotor.setPower(backRightPower * speedMultiplier);
    }

    public void driveRobotCentric(double y, double x, double rot) {
        driveRobotCentric(false, y, x, rot);
    }

    public void driveRobotCentric(boolean slowMode, double y, double x, double rot) {
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rot), 1);
        double speedMultiplier = slowMode ? SLOW_MODE_DRIVE_SPEED:DEFAULT_DRIVE_SPEED;
        double frontLeftPower = (y + x + rot) / denominator;
        double backLeftPower = (y - x + rot) / denominator;
        double frontRightPower = (y - x - rot) / denominator;
        double backRightPower = (y + x - rot) / denominator;

        frontLeftMotor.setPower(frontLeftPower * speedMultiplier);
        backLeftMotor.setPower(backLeftPower * speedMultiplier);
        frontRightMotor.setPower(frontRightPower * speedMultiplier);
        backRightMotor.setPower(backRightPower * speedMultiplier);
    }

}

