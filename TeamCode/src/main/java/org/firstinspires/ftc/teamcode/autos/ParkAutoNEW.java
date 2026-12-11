package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.*;
import org.firstinspires.ftc.teamcode.Robot;

@Autonomous(name = "NEWPark")
public class ParkAutoNEW extends LinearOpMode {

    private static final double TURN_ANGLE_RAD = Math.toRadians(90.0);
    private static final double ANGLE_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double MAX_TURN_POWER = 0.8;
    private static final double MIN_TURN_POWER = 0.2;
    private static final double TURN_KP = 0.85;
    private static final double TURN_TIMEOUT_SEC = 2.5;

    private Robot robot;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap, telemetry);

        waitForStart();

        if (!opModeIsActive()) return;

        robot.setIntakeState(IntakeStates.INTAKING);
        updateSubsystems();

        shoot();
        turnLeft();
        haltDriveMotors();
        waitAndUpdate(300);

        goLeft();
        waitAndUpdate(1000);
        haltDriveMotors();
        waitAndUpdate(1000);

        driveForward();
        waitAndUpdate(1700);
        haltDriveMotors();
        waitAndUpdate(1200);

        driveBackward();
        waitAndUpdate(770);
        haltDriveMotors();
        waitAndUpdate(1000);

        turnRight();
        haltDriveMotors();
        waitAndUpdate(300);

        driveBackward();
        waitAndUpdate(300);
        haltDriveMotors();
        waitAndUpdate(200);

        shoot();

        turnLeft();
        haltDriveMotors();
        waitAndUpdate(1000);

        goLeft();
        waitAndUpdate(1000);
        haltDriveMotors();
        waitAndUpdate(1000);

        driveForward();
        waitAndUpdate(1400);
        haltDriveMotors();
        waitAndUpdate(1200);

        goRight();
        waitAndUpdate(1800);
        haltDriveMotors();
        waitAndUpdate(1500);

        driveForward();
        waitAndUpdate(700);
        haltDriveMotors();
        waitAndUpdate(1200);

        goRight();
        waitAndUpdate(300);
        haltDriveMotors();

        robot.setIntakeState(IntakeStates.IDLE);
        robot.setShooterState(ShooterStates.IDLE);
        updateSubsystems();
    }

    private void updateSubsystems() {
        robot.updateOdometry();
        robot.handleIntake();
        robot.handleShooter();
        telemetry.update();
    }

    private void waitAndUpdate(long durationMs) throws InterruptedException {
        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime) < durationMs) {
            updateSubsystems();
            sleep(20);
        }
    }

    private void haltDriveMotors() {
        robot.mecanumDrive.driveRobotCentric(0.0, 0.0, 0.0);
    }

    private void driveForward() {
        robot.mecanumDrive.driveRobotCentric(0.5, 0.0, 0.0);
    }

    private void driveBackward() {
        robot.mecanumDrive.driveRobotCentric(-1.0, 0.0, 0.0);
    }

    private void turnLeft() throws InterruptedException {
        // Adjust sign (+TURN_ANGLE_DEG vs -TURN_ANGLE_DEG) if your heading increases clockwise
        turnByAngle(TURN_ANGLE_RAD);
    }

    private void turnRight() throws InterruptedException {
        // Adjust sign (-TURN_ANGLE_DEG vs +TURN_ANGLE_DEG) if your heading increases clockwise
        turnByAngle(-TURN_ANGLE_RAD);
    }

    private void turnByAngle(double deltaAngleDeg) throws InterruptedException {
        updateSubsystems();
        double targetHeading = normalizeAngle(robot.getRobotHeading() + deltaAngleDeg);
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < TURN_TIMEOUT_SEC) {
            updateSubsystems();
            double currentHeading = robot.getRobotHeading();
            double error = normalizeAngle(targetHeading - currentHeading);

            if (Math.abs(error) <= ANGLE_TOLERANCE_RAD) {
                break;
            }

            double turnPower = Range.clip(Math.abs(error) * TURN_KP, MIN_TURN_POWER, MAX_TURN_POWER);
            // Positive error = turn left (CCW); flip sign on turnPower if your turn axis is inverted
            double signedTurn = (error > 0) ? turnPower : -turnPower;

            robot.mecanumDrive.driveRobotCentric(0.0, 0.0, signedTurn);
            telemetry.addData("Target Heading", targetHeading);
            telemetry.addData("Current Heading", currentHeading);
            telemetry.addData("Heading Error", error);
            sleep(20);
        }

        haltDriveMotors();
    }

    private double normalizeAngle(double angleDeg) {
        while (angleDeg > 180.0) angleDeg -= 360.0;
        while (angleDeg < -180.0) angleDeg += 360.0;
        return angleDeg;
    }

    private void goLeft() {
        robot.mecanumDrive.driveRobotCentric(0.0, -0.7, 0.0);
    }

    private void goRight() {
        robot.mecanumDrive.driveRobotCentric(0.0, 0.7, 0.0);
    }

    private void shoot() throws InterruptedException {
        robot.setShooterState(ShooterStates.CHARGING);
        waitAndUpdate(1000);

        robot.setShooterState(ShooterStates.SHOOTING);
        waitAndUpdate(7000);

        robot.setShooterState(ShooterStates.IDLE);
        updateSubsystems();
    }
}