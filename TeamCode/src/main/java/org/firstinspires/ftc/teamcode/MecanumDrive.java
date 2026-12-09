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

    Gamepad gamepad;

    private double botHeading;

    MecanumDrive(DcMotor frontLeftMotor, DcMotor backLeftMotor,
                 DcMotor frontRightMotor, DcMotor backRightMotor,
                 Gamepad gamepad) {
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

        this.gamepad = gamepad;
    }

    /**
     * Gets the speed multiplier depending on the slow mode
     * @param slowMode If slow mode is ON or OFF
     * @param slowModeSpeed Slow mode ON drive speed multiplier
     * @param defaultSpeed Slow mode OFF drive speed multiplier
     * @return appropriate speed multiplier
     */
    public static double getSpeedMultiplier(boolean slowMode, double slowModeSpeed, double defaultSpeed) {
        return slowMode ? slowModeSpeed : defaultSpeed;
    }

    public void driveFieldCentric(GoBildaPinpointDriver odo) {
        driveFieldCentric(odo, DEFAULT_DRIVE_SPEED);
    }

    public void driveFieldCentric(GoBildaPinpointDriver odo, double speedMultiplier) {
        driveFieldCentric(odo, speedMultiplier,
                -gamepad.left_stick_y,
                gamepad.left_stick_x,
                gamepad.right_stick_x);
    }

    public void driveFieldCentric(GoBildaPinpointDriver odo, double speedMultiplier, double y, double x, double rx) {
        botHeading = odo.getPosition().getHeading(AngleUnit.RADIANS);
       // double turretAngle = (turret.getPosition()/TICKS_PER_REV)*360;
        if (gamepad.options) {
            odo.setHeading(0,AngleUnit.RADIANS);
        }

        // Rotate the translation vector by -heading
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        // rotX *= 1.1; // counteract imperfect strafing

        // Normalize so no wheel exceeds 1.0 and ratios are preserved
        double denominator     = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower  = (rotY + rotX + rx) / denominator;
        double backLeftPower   = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower  = (rotY + rotX - rx) / denominator;

        frontLeftMotor.setPower(frontLeftPower * speedMultiplier);
        backLeftMotor.setPower(backLeftPower * speedMultiplier);
        frontRightMotor.setPower(frontRightPower * speedMultiplier);
        backRightMotor.setPower(backRightPower * speedMultiplier);
    }

    public void driveRobotCentric(double y, double x, double rot) {
        driveRobotCentric(DEFAULT_DRIVE_SPEED, y, x, rot);
    }

    public void driveRobotCentric(double speedMultiplier, double y, double x, double rot) {
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rot), 1);
        double frontLeftPower = (y + x + rot) / denominator;
        double backLeftPower = (y - x + rot) / denominator;
        double frontRightPower = (y - x - rot) / denominator;
        double backRightPower = (y + x - rot) / denominator;

        frontLeftMotor.setPower(frontLeftPower * speedMultiplier);
        backLeftMotor.setPower(backLeftPower * speedMultiplier);
        frontRightMotor.setPower(frontRightPower * speedMultiplier);
        backRightMotor.setPower(backRightPower * speedMultiplier);
    }

    public double getBotHeading() {
        return botHeading;
    }
}

