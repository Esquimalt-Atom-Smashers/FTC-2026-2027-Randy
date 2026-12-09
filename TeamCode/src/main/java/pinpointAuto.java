
//package org.firstinspires.ftc.teamcode.autos;


//package org.firstinspires.ftc.teamcode;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Locale;

@Autonomous(name = "pinpointAuto")
public class pinpointAuto {


     GoBildaPinpointDriver odo;

    DcMotor frontLeftMotor;
    DcMotor backLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backRightMotor;
    DcMotor intake;

    DcMotorEx shooter;


    DcMotor transfer;
    DcMotor kicker;

    public void runOpMode() throws InterruptedException {
        // Declare our motors
        // Make sure your ID's match your configuration

        frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        backRightMotor = hardwareMap.dcMotor.get("backRightMotor");
        intake = hardwareMap.dcMotor.get("intake");
        shooter = (DcMotorEx) hardwareMap.dcMotor.get("shooter");

        transfer = hardwareMap.dcMotor.get("transfer");
        kicker = hardwareMap.dcMotor.get("kicker");


        shooter = (DcMotorEx) hardwareMap.dcMotor.get("shooter");

        shooter.setVelocityPIDFCoefficients(170, 0, 0, 11.3);

        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");



        waitForStart();


        updateOdometry();

        intake.setPower(1.0);



        Pose2D pos = odo.getPosition();
        String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Position", data);

            /*
            gets the current Velocity (x & y in mm/sec and heading in degrees/sec) and prints it.
             */
        String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        telemetry.addData("Velocity", velocity);



        odo.setOffsets(-185.0, -120.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        odo.resetPosAndIMU();
        Pose2D startingPosition = new Pose2D(DistanceUnit.INCH, -12,-62, AngleUnit.RADIANS, 0);
        odo.setPosition(startingPosition);


        if (opModeIsActive()) {
            // 3. Autonomous Movements (Target X in mm, Target Y in mm, Target Heading in degrees, Max Speed)
            // Drive forward 600mm (~24 inches)
            driveToPosition(600, 0, 0, 0.5);

            // Strafe left 400mm while holding 0-degree heading
            driveToPosition(600, 400, 0, 0.5);

            // Rotate 90 degrees in place
            driveToPosition(600, 400, 90, 0.4);
        }

        while (opModeIsActive()) {
            // Always call update() once per loop to fetch fresh I2C data
            odo.update();
            Pose2D positonCurrent = odo.getPosition();

            double currentX = pos.getX(DistanceUnit.MM);
            double currentY = pos.getY(DistanceUnit.MM);
            double currentHeading = pos.getHeading(AngleUnit.DEGREES);
        }

    }




    public void updateOdometry() {
        odo.update();

    }
}
