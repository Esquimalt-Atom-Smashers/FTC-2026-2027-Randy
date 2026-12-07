package org.firstinspires.ftc.teamcode;

import static com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection.FORWARD;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;



//package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


import java.util.Locale;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.Constants.*;



@TeleOp(name = "MECHAATOM")
public class Teleop extends LinearOpMode {

    GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer

    double oldTime = 0;

    @Override
    public void runOpMode() throws InterruptedException {
    //     Declare our motors
     //    Make sure your ID's match your configuration
        IMU imu = hardwareMap.get(IMU.class, "odo");
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");
//        imu.initialize(new IMU.Parameters(
//                new RevHubOrientationOnRobot(
//                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
//                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        MecanumDrive mecanumDrive = new MecanumDrive(
                hardwareMap.dcMotor.get("frontLeftMotor"),
                hardwareMap.dcMotor.get("backLeftMotor"),
                hardwareMap.dcMotor.get("frontRightMotor"),
                hardwareMap.dcMotor.get("backRightMotor"),
                gamepad1
        );

        Servo turret = hardwareMap.servo.get("turret");
        DcMotor intake = hardwareMap.dcMotor.get("intake");
        CRServo intakeHelperLeft = hardwareMap.crservo.get("spinyWheel1");
        CRServo intakeHelperRight = hardwareMap.crservo.get("spinyWheel2");
        IntakeStates intakeState = IntakeStates.IDLE;

        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");
        odo.setOffsets(-185.0, -120.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        GoBildaPinpointDriver.EncoderDirection GoBildaPinpointDrive = FORWARD;
        odo.setEncoderDirections(FORWARD, GoBildaPinpointDrive);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        DcMotor transfer = hardwareMap.dcMotor.get("transfer");
        DcMotor kicker = hardwareMap.dcMotor.get("kicker");
        Servo blocker = hardwareMap.servo.get("blocker");
        odo.resetPosAndIMU();
        Pose2D startingPosition = new Pose2D(DistanceUnit.INCH, -12,-62, AngleUnit.RADIANS, 0);
        odo.setPosition(startingPosition);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", odo.getYawScalar());
        telemetry.update();



        // Wait for the game to start (driver presses START)
        waitForStart();

        if (isStopRequested()) return;
        resetRuntime();


        DcMotorEx flywheel = (DcMotorEx) hardwareMap.dcMotor.get("shooter");

//        DcMotor frontLeftMotor  = hardwareMap.dcMotor.get("frontLeftMotor");
//        DcMotor backLeftMotor   = hardwareMap.dcMotor.get("backLeftMotor");
//        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
//        DcMotor backRightMotor  = hardwareMap.dcMotor.get("backRightMotor");
//        DcMotor intake = hardwareMap.dcMotor.get("intake");
//        DcMotor transfer = hardwareMap.dcMotor.get("transfer");
//        DcMotor kicker = hardwareMap.dcMotor.get("kicker");
//        CRServo spinyWheel1 = hardwareMap.crservo.get(" spinyWheel1");
//        CRServo spinyWheel2 = hardwareMap.crservo.get(" spinyWheel2");
//        Servo blocker = hardwareMap.servo.get("blocker");
//
//        DcMotorEx shooter = (DcMotorEx) hardwareMap.dcMotor.get("shooter");

        // Flywheel PID
//        double flywheelP = 170;
//        double flywheelI = 0.0;
//        double flywheelD = 0.0;
//        double flywheelF = 11.2;
//        flywheel.setVelocityPIDFCoefficients(flywheelP, flywheelI, flywheelD, flywheelF);

        double flywheelTargetVelocityRPM = DEFAULT_FLYWHEEL_TARGET_VELOCITY_RPM;

        double kickerTimeoutTimer = 0.0;



       // if (isStopRequested()) return;

        while (opModeIsActive()) {

            odo.update();
            if (gamepad1.a){
                odo.resetPosAndIMU(); //resets the position to 0 and recalibrates the IMU
            }

            if (gamepad1.b){
                odo.recalibrateIMU(); //recalibrates the IMU without resetting position
            }
            double newTime = getRuntime();
            double loopTime = newTime-oldTime;
            double frequency = 1/loopTime;
            oldTime = newTime;
            Pose2D pos = odo.getPosition();
            String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Position", data);
            String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            telemetry.addData("Velocity", velocity);
            telemetry.addData("Status", odo.getDeviceStatus());

            telemetry.addData("Pinpoint Frequency", odo.getFrequency()); //prints/gets the current refresh rate of the Pinpoint

            telemetry.addData("REV Hub Frequency: ", frequency); //prints the control system refresh rate
            telemetry.update();

            //------------------------------------------------------------------------------------------------
            // Controller Input
            //------------------------------------------------------------------------------------------------

            // full motor reverse for spitting out balls
            if (gamepad1.back) {
                blocker.setPosition(BLOCKER_OPEN_POSITION);
                intake.setPower(OUTTAKING_POWER);
                transfer.setPower(TRANSFER_OUT_POWER);
                kicker.setPower(KICKER_POWER_REVERSE);
            } else {
                // Intake states
                if (gamepad1.left_trigger >= TRIGGER_THRESHOLD) {
                    intakeState = IntakeStates.OUTTAKING;
                } else if (gamepad1.right_trigger >= TRIGGER_THRESHOLD) {
                    intakeState = IntakeStates.INTAKING;
                } else {
                    intakeState = IntakeStates.IDLE;
                }

                // If the flywheel velocity is at target velocity then turn on kicker and open blocker,
                // otherwise if it has been more than KICKER_TIMEOUT_SECONDS since the blocker was open, turn off the kicker (To prevent jamming)
                if (gamepad1.a) {
                    boolean atFlywheelVelocity = Math.abs(flywheel.getVelocity() - flywheelTargetVelocityRPM) <= FLYWHEEL_RPM_TOLERANCE;
                    if (atFlywheelVelocity) {
                        kicker.setPower(KICKER_POWER_SHOOTING);
                        blocker.setPosition(BLOCKER_OPEN_POSITION);
                        kickerTimeoutTimer = getRuntime();
                    }
                } else {
                    blocker.setPosition(BLOCKER_CLOSED_POSITION);
                    if (getRuntime() > (kickerTimeoutTimer + KICKER_TIMEOUT_SECONDS)) {
                        kicker.setPower(0.0);
                    }
                }

            }

            //------------------------------------------------------------------------------------------------
            // Update Subsystems
            //------------------------------------------------------------------------------------------------

            // Update the intake and its helper motors power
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

            flywheel.setVelocity(flywheelTargetVelocityRPM);
            transfer.setPower(TRANSFER_IN_POWER);
//
//             Field centric drive
            mecanumDrive.driveFieldCentric(odo,
                    MecanumDrive.getSpeedMultiplier(
                            gamepad1.right_bumper,
                            SLOW_MODE_DRIVE_SPEED,
                            DEFAULT_DRIVE_SPEED));

            //------------------------------------------------------------------------------------------------
            // Telemetry
            //------------------------------------------------------------------------------------------------

            double botHeading = odo.getPosition().getHeading(AngleUnit.RADIANS);

//            telemetry.addData("yaw", botHeading);
//            telemetry.addData("RPM", flywheel.getVelocity());
//            telemetry.addData("Target RPM", flywheelTargetVelocityRPM);
//            telemetry.addData("BlockerPos", blocker.getPosition());
//            telemetry.addData("flywheelP x ", flywheelP);
//            telemetry.addData("flywheelD y ", flywheelD);
//            telemetry.addData("flywheelF b ", flywheelF);

           // telemetry.update();
        }
    }
}

            /* PID TUNING (CODE FOR LATER)

        double increment = 0.1;
                // Track previous D-pad states so holding the button doesn't rapidly spam changes
        boolean prevDpadUp = false;
        boolean prevDpadDown = false;



                // Detect single button presses (rising edge) for D-pad Up and Down
                boolean dpadUpPressed = gamepad1.dpad_up && !prevDpadUp;
                boolean dpadDownPressed = gamepad1.dpad_down && !prevDpadDown;

                // Update previous states for the next loop iteration
                prevDpadUp = gamepad1.dpad_up;
                prevDpadDown = gamepad1.dpad_down;

                // Determine direction (+1 for up, -1 for down, 0 for neither)
                int direction = 0;
                if (dpadUpPressed) {
                    direction = 1;
                } else if (dpadDownPressed) {
                    direction = -1;
                }

                // Apply changes only when D-pad Up or Down is newly pressed
                if (direction != 0) {
                    // If X is pressed, change flywheelP values by the increment
                    if (gamepad1.x) {
                        flywheelP += direction * increment;
                    } else if (gamepad1.right_bumper) {
                        flywheelTargetVelocityRPM += increment * direction;
                    }
                    // If Y is pressed, change flywheelD values by the increment
                    else if (gamepad1.y) {
                        flywheelD += direction * increment;
                    }
                    // If B is pressed, change flywheelF values by the increment
                    else if (gamepad1.b) {
                        flywheelF += direction * increment;
                    }
                    // If Left Bumper is pressed, change increment by an order of magnitude (x10 or /10)
                    else if (gamepad1.left_bumper) {
                        if (direction > 0) {
                            increment *= 10.0;
                        } else {
                            increment /= 10.0;
                        }
                    }
                    flywheel.setVelocityPIDFCoefficients(flywheelP, 0, flywheelD, flywheelF);
                }
             */