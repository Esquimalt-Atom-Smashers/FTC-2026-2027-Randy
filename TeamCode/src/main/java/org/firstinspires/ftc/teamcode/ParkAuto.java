package org.firstinspires.ftc.teamcode;


//package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.Servo;


@Autonomous(name = "AtomAutoShootTwice")
public class ParkAuto extends LinearOpMode {

    DcMotor frontLeftMotor;
    DcMotor backLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backRightMotor;
    DcMotor intake;

    DcMotorEx shooter;




    DcMotor transfer;
    DcMotor kicker;
    CRServo spinyWheel1;
    CRServo spinyWheel2;
    Servo blocker;



    public void runOpMode() throws InterruptedException {
        // Declare our motors
        // Make sure your ID's match your configuration

        frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        backRightMotor = hardwareMap.dcMotor.get("backRightMotor");
        intake = hardwareMap.dcMotor.get("intake");
        shooter = (DcMotorEx) hardwareMap.dcMotor.get("shooter");
        spinyWheel1 = hardwareMap.crservo.get(" spinyWheel1");
        spinyWheel2 = hardwareMap.crservo.get(" spinyWheel2");
        transfer = hardwareMap.dcMotor.get("transfer");
        kicker  = hardwareMap.dcMotor.get("kicker");
        blocker  = hardwareMap.servo.get("blocker");


        shooter = (DcMotorEx) hardwareMap.dcMotor.get("shooter");

        shooter.setVelocityPIDFCoefficients(170,0,0,11.3);

        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

//        double flywheelTargetVelocity = 1550.0;
//        final double flywheelRPMTolerance = 200.0;

        waitForStart();

        intake.setPower(1.0);
        spinyWheel1.setPower(1.0);
        spinyWheel2.setPower(-1.0);

        shoot();
        turnLeft();
        haltDriveMotors();
        sleep(1000);
        goLeft();
        sleep(1000);
        haltDriveMotors();
        sleep(1000);
        driveForward();
        sleep(1700);
        haltDriveMotors();
        sleep(1200);
        reverseOnward();
        sleep(770);
        haltDriveMotors();
        sleep(1000);
        turnRight();
        haltDriveMotors();
        sleep(300);
        reverseOnward();
        sleep(300);
        haltDriveMotors();
        sleep(200);
        shoot();

        turnLeft();
        haltDriveMotors();
        sleep(1000);
        goLeft();
        sleep(1000);
        haltDriveMotors();
        sleep(1000);
        driveForward();
        sleep(1400);
        haltDriveMotors();
        sleep(1200);
        goRight();
        sleep(1800);
        haltDriveMotors();
        sleep(1500);
        driveForward();
        sleep(700);
        haltDriveMotors();
        sleep(1200);
        goRight();
        sleep(300);
        haltDriveMotors();


//        goRight();
//        sleep(1900);
//        haltDriveMotors();
//        sleep(1500);
//        driveForward();
//        sleep(600);
//        haltDriveMotors();




//        driveForward();
//        sleep(500);
//        haltDriveMotors();
//        sleep(500);
//        turnRight();
//        haltDriveMotors();
//        sleep(500);
//        turnLeft();
//        haltDriveMotors();
//        sleep(500);
//        reverseOnward();
//        sleep(500);
//        haltDriveMotors();
//        sleep(500);
//        goRight();
//        sleep(500);
//        haltDriveMotors();
//        sleep(500);
//        goLeft();
//        sleep(500);
//        haltDriveMotors();


    }

    private void haltDriveMotors()
    {
        frontLeftMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
    }
    private void driveForward()
    {
        frontLeftMotor.setPower(0.5);
        backLeftMotor.setPower(0.5);
        frontRightMotor.setPower(0.5);
        backRightMotor.setPower(0.5);
    }

    private void reverseOnward()
    {
        frontLeftMotor.setPower(-1.0);
        backLeftMotor.setPower(-1.0);
        frontRightMotor.setPower(-1.0);
        backRightMotor.setPower(-1.0);
    }

    private void turnLeft()
    {
        frontLeftMotor.setPower(-1.0);
        backLeftMotor.setPower(-1.0);
        frontRightMotor.setPower(1.0);
        backRightMotor.setPower(1.0);
        sleep(405);

    }

    private void turnRight()
    {
        frontLeftMotor.setPower(1.0);
        backLeftMotor.setPower(1.0);
        frontRightMotor.setPower(-1.0);
        backRightMotor.setPower(-1.0);
        sleep(405);
    }

    private void goLeft()
    {
        frontLeftMotor.setPower(-0.7);
        backLeftMotor.setPower(0.7);
        frontRightMotor.setPower(0.7);
        backRightMotor.setPower(-0.7);


    }

    private void goRight()
    {
        frontLeftMotor.setPower(1.0);
        backLeftMotor.setPower(-1.0);
        frontRightMotor.setPower(-1.0);
        backRightMotor.setPower(1.0);

    }
    private void shoot()
    {
        shooter.setVelocity(1600);
        kicker.setPower(-0.7);
        sleep(1000);
        blocker.setPosition(1.0);
        transfer.setPower(-1.0);
        sleep(7000);
        kicker.setPower(0.0);
        shooter.setVelocity(0);
        blocker.setPosition(0.6);
        transfer.setPower(0.0);




    }


}
