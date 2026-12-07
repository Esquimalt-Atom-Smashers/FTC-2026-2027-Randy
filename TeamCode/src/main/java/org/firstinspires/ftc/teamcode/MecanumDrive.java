package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import com.qualcomm.robotcore.hardware.Gamepad;

public class MecanumDrive {
    DcMotor frontLeftMotor;
    DcMotor backLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backRightMotor;

    Gamepad gamepad;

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
        driveFieldCentric(odo, 1.0);
    }

    public void driveFieldCentric(GoBildaPinpointDriver imu, double speedMultiplier) {
        double botHeading = imu.getPosition().getHeading(AngleUnit.RADIANS);
        double y  = -gamepad.left_stick_y;
        double x  =  gamepad.left_stick_x;
        double rx =  gamepad.right_stick_x;

        if (gamepad.options) {
            Pose2D currentPos = imu.getPosition();

            imu.setPosition(new Pose2D(
                    DistanceUnit.MM,
                    currentPos.getX(DistanceUnit.MM),
                    currentPos.getY(DistanceUnit.MM),
                    AngleUnit.RADIANS,
                    0.0
            ));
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

    // TODO: add robot centric drive
}
