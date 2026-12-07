package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.Constants.*;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Locale;

@TeleOp(name = "Teleop")
public class Teleop extends OpMode {
    // Declare our motors
    // Make sure your ID's match your configuration
    Robot robot;

    double kickerTimeoutTimer = 0.0;
    double oldTime = 0.0;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry, gamepad1);


    }

    @Override
    public void loop() {
        robot.odo.update();

        double newTime = getRuntime();
        double loopTime = newTime-oldTime;
        double frequency = 1/loopTime;
        oldTime = newTime;
        Pose2D pos = robot.odo.getPosition();
        String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Position", data);
        String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", robot.odo.getVelX(DistanceUnit.MM), robot.odo.getVelY(DistanceUnit.MM), robot.odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        telemetry.addData("Velocity", velocity);
        telemetry.addData("Status", robot.odo.getDeviceStatus());

        telemetry.addData("Pinpoint Frequency", robot.odo.getFrequency()); //prints/gets the current refresh rate of the Pinpoint

        telemetry.addData("REV Hub Frequency: ", frequency); //prints the control system refresh rate
        telemetry.update();

        //------------------------------------------------------------------------------------------------
        // Controller Input
        //------------------------------------------------------------------------------------------------

        // full motor reverse for spitting out balls
        if (gamepad1.back) {
            robot.fullMotorReverse();
        } else {
            // Intake states
            if (gamepad1.right_trigger >= TRIGGER_THRESHOLD) {
                robot.setIntakeState(IntakeStates.OUTTAKING);
            } else if (gamepad1.left_trigger >= TRIGGER_THRESHOLD) {
                robot.setIntakeState(IntakeStates.INTAKING);
            } else {
                robot.setIntakeState(IntakeStates.IDLE);
            }

            // If the flywheel velocity is at target velocity then turn on kicker and open blocker,
            // otherwise if it has been more than KICKER_TIMEOUT_SECONDS since the blocker was closed, turn off the kicker (To prevent jamming)
            if (gamepad1.a) {
                if (robot.isFlywheelAtVelocity()) {
                    robot.setShooterState(ShooterStates.SHOOTING);
                    kickerTimeoutTimer = getRuntime();
                } else {
                    robot.setShooterState(ShooterStates.CHARGING);
                }
            } else {
                if (getRuntime() > (kickerTimeoutTimer + KICKER_TIMEOUT_SECONDS)) {
                    robot.setShooterState(ShooterStates.CHARGING);
                } else {
                    robot.setShooterState(ShooterStates.CHARGING_WITH_KICKER);
                }
            }
        }

        //------------------------------------------------------------------------------------------------
        // Update Subsystems
        //------------------------------------------------------------------------------------------------

        robot.handleIntake();
        robot.handleShooter();

        robot.mecanumDrive.driveFieldCentric(robot.imu,
                MecanumDrive.getSpeedMultiplier(
                        gamepad1.right_bumper,
                        SLOW_MODE_DRIVE_SPEED,
                        DEFAULT_DRIVE_SPEED));

        //------------------------------------------------------------------------------------------------
        // Telemetry
        //------------------------------------------------------------------------------------------------

        telemetry.addData("yaw", robot.getRobotHeading());
        telemetry.addData("X offset", robot.odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", robot.odo.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", robot.odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", robot.odo.getYawScalar());
        telemetry.update();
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