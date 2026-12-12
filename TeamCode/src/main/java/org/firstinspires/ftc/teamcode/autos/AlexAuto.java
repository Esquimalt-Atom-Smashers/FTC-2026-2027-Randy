package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.Constants.POLLINATOR_UP;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.IntakeStates;
import org.firstinspires.ftc.teamcode.Constants.ShooterStates;
import org.firstinspires.ftc.teamcode.Robot;

@Autonomous(name = "AlexTipsTwiceAndParks")
public class AlexAuto extends LinearOpMode {

    private static final double TURN_ANGLE_RAD = Math.toRadians(90.0);
    private static final double ANGLE_TOLERANCE_RAD = Math.toRadians(3.0);
    private static final double MAX_TURN_POWER = 0.65;
    private static final double MIN_TURN_POWER = 0.12;
    private static final double TURN_KP = 0.25;
    private static final double TURN_TIMEOUT_SEC = 2.5;

    // Set to -1.0 if positive turn power decreases getRobotHeading() (or vice versa)
    private static final double TURN_SIGN = 1.0;

    private Robot robot;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new Robot(hardwareMap, telemetry);
        robot.pollinator.setPosition(POLLINATOR_UP);

        waitForStart();
        robot.shooter.aimTurret(robot.getRobotHeading());


        if (!opModeIsActive()) return;

        robot.pollinator.setPosition(POLLINATOR_UP);
        robot.setIntakeState(IntakeStates.INTAKING);
        updateSubsystems();

        shoot();
        turnLeft();
        haltDriveMotors();
        waitAndUpdate(300);

        goLeft();
        waitAndUpdate(300);
        haltDriveMotors();
        waitAndUpdate(300);

        driveForward();
        waitAndUpdate(1700);
        goLeft();
        waitAndUpdate(100);
        goRight();
        waitAndUpdate(200);
        haltDriveMotors();
        waitAndUpdate(120);

       driveBackward();
       waitAndUpdate(280);
       haltDriveMotors();
        waitAndUpdate(100);

        goLeft();
        waitAndUpdate(150);
        haltDriveMotors();
        waitAndUpdate(100);

          goRight();
        waitAndUpdate(3100);
          haltDriveMotors();
          waitAndUpdate(1000);

        turnLeft();
        haltDriveMotors();
        waitAndUpdate(300);

        goLeft();
        waitAndUpdate(650);
        haltDriveMotors();
        waitAndUpdate(100);

        driveBackward();
        waitAndUpdate(400);
        haltDriveMotors();
        waitAndUpdate(200);

        shoot();

        driveForward();
        waitAndUpdate(400);
        haltDriveMotors();
        waitAndUpdate(100);

        goRight();
        waitAndUpdate(1500);
        haltDriveMotors();
        waitAndUpdate(100);

        driveForward();
        waitAndUpdate(150);
        haltDriveMotors();
        waitAndUpdate(100);

        goRight();
        waitAndUpdate(200);
        haltDriveMotors();
        waitAndUpdate(100);

//        turnLeft();
//        haltDriveMotors();
//        waitAndUpdate(800);
//
//        goLeft();
//        waitAndUpdate(1000);
//        haltDriveMotors();
//        waitAndUpdate(100);
//
//        driveForward();
//        waitAndUpdate(1400);
//        haltDriveMotors();
//        waitAndUpdate(200);
//
//        goRight();
//        waitAndUpdate(1800);
//        haltDriveMotors();
//        waitAndUpdate(100);
//
//        driveForward();
//        waitAndUpdate(700);
//        haltDriveMotors();
//        waitAndUpdate(200);
//
//        goRight();
//        waitAndUpdate(600);
//        haltDriveMotors();

        robot.setIntakeState(IntakeStates.IDLE);
        robot.setShooterState(ShooterStates.IDLE);
        updateSubsystems();
    }

    private void updateSubsystems() {
        robot.updateOdometry();
        robot.pollinator.setPosition(POLLINATOR_UP);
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
        turnByAngle(-TURN_ANGLE_RAD);
    }

    private void turnRight() throws InterruptedException {
        turnByAngle(TURN_ANGLE_RAD);
    }

    private void turnByAngle(double deltaAngleRad) throws InterruptedException {
        updateSubsystems();
        double targetHeading = normalizeAngleRad(robot.getRobotHeading() + deltaAngleRad);
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < TURN_TIMEOUT_SEC) {
            updateSubsystems();
            double currentHeading = robot.getRobotHeading();
            double error = normalizeAngleRad(targetHeading - currentHeading);

            if (Math.abs(error) <= ANGLE_TOLERANCE_RAD) {
                break;
            }

            double turnPower = Range.clip(Math.abs(error) * TURN_KP, MIN_TURN_POWER, MAX_TURN_POWER);
            double signedTurn = TURN_SIGN * ((error > 0) ? turnPower : -turnPower);

            robot.mecanumDrive.driveRobotCentric(0.0, 0.0, signedTurn);
            telemetry.addData("Target Heading (rad)", targetHeading);
            telemetry.addData("Current Heading (rad)", currentHeading);
            telemetry.addData("Heading Error (rad)", error);
            telemetry.update();
            sleep(20);
        }

        haltDriveMotors();
    }

    private double normalizeAngleRad(double angleRad) {
        while (angleRad > Math.PI) angleRad -= 2.0 * Math.PI;
        while (angleRad < -Math.PI) angleRad += 2.0 * Math.PI;
        return angleRad;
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
        waitAndUpdate(2000);

        robot.setShooterState(ShooterStates.IDLE);
        updateSubsystems();
    }
}