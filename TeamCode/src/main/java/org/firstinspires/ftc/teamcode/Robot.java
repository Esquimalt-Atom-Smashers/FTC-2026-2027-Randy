package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Constants.*;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.Locale;
@Config
public class Robot {
    HardwareMap hwMap;
    Telemetry telemetry;


    public final GoBildaPinpointDriver odo;

    public final VanillaMECHAATOM mecanumDrive;

    public final Shooter shooter;

    public final DcMotor intake;
    private VoltageSensor ExpansionHub2_VoltageSensor;

    public final DcMotor transfer;
    public final DcMotor kicker;
    public final DcMotorEx flywheel;
    public final Servo turret;
    public final Servo pollinator;

    public IntakeStates intakeState = IntakeStates.IDLE;
    public ShooterStates shooterStates = ShooterStates.IDLE;

    private double flywheelTargetRPM = DEFAULT_FLYWHEEL_TARGET_RPM;

    double oldTime = 0.0;
    private double cachedVoltage;
    private ElapsedTime voltageTimer;


    public static class Params {
        public double additionalFirePower = 0.0;
        public double kS = 0.07;
        public double kV = 0.000165;
        public double nominalVoltage = 13.0;

        public double P = 0.007;
        public double I = 0;
        public double D = 0.0000001;
    }
    public static Params PARAMS = new Params();
    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hwMap = hardwareMap;
        this.telemetry = telemetry;

        mecanumDrive = new VanillaMECHAATOM(
                hwMap.dcMotor.get("frontLeftMotor"),
                hwMap.dcMotor.get("backLeftMotor"),
                hwMap.dcMotor.get("frontRightMotor"),
                hwMap.dcMotor.get("backRightMotor")
        );
        turret = hardwareMap.servo.get("turret");
        shooter = new Shooter(turret);

        ExpansionHub2_VoltageSensor = hardwareMap.get(VoltageSensor.class, "Expansion Hub 2");

        voltageTimer = new ElapsedTime();
        voltageTimer.reset();
        intake = hwMap.dcMotor.get("intake");

        transfer = hwMap.dcMotor.get("transfer");
        kicker = hwMap.dcMotor.get("kicker");
        pollinator = hwMap.servo.get("pollinator");

        flywheel = (DcMotorEx) hwMap.dcMotor.get("shooter");

        odo = hwMap.get(GoBildaPinpointDriver.class,"odo");
        odo.setOffsets(-185.0, -120.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        odo.resetPosAndIMU();
        Pose2D startingPosition = new Pose2D(DistanceUnit.INCH, -12,-62, AngleUnit.RADIANS, 0);
        odo.setPosition(startingPosition);

       // turret.scaleRange(0.7, 1.9); // need to actually find the right range
    }
    public void resetHeading(){
        odo.setHeading(0,AngleUnit.RADIANS);
    }

    public void fullMotorReverse() {
        intakeState = IntakeStates.OUTTAKING;
        shooterStates = ShooterStates.REVERSING;
    }

    public void setIntakeState(IntakeStates state) {
        intakeState = state;
    }

    public void setShooterState(ShooterStates state) {
        shooterStates = state;
    }

    // Update the intake and its helper motors power based on the current intake state
    public void handleIntake() {
        switch (intakeState) {
            case INTAKING:
                intake.setPower(INTAKING_POWER);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case OUTTAKING:
                intake.setPower(OUTTAKING_POWER);
                break;
            case IDLE:
            default:
                intake.setPower(INTAKE_IDLE_POWER);
                break;
        }
    }

    public void handleShooter() {
        switch (shooterStates) {
            case SHOOTING:
                flywheel.setPower(flywheelFeedForward(getFlywheelTargetRPM(), true) + flywheelCustomPID(getFlywheelTargetRPM()));
                kicker.setPower(KICKER_POWER_SHOOTING);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case CHARGING:
                flywheel.setPower(flywheelFeedForward(getFlywheelTargetRPM(), false) + flywheelCustomPID(getFlywheelTargetRPM()));
                kicker.setPower(KICKER_POWER_IDLE);
                transfer.setPower(TRANSFER_IN_POWER);
                break;
            case REVERSING:
                kicker.setPower(KICKER_POWER_REVERSE);
                transfer.setPower(TRANSFER_OUT_POWER);
                break;
            case IDLE:
            default:
                kicker.setPower(KICKER_POWER_IDLE);
                flywheel.setPower(flywheelFeedForward(IDLE_FLYWHEEL_TARGET_RPM, false) + flywheelCustomPID(IDLE_FLYWHEEL_TARGET_RPM));
                break;
        }
    }

    public void updateOdometry() {
        odo.update();
    }



    public void odometryTelemetry(double runTime) {
        oldTime = runTime;
        double loopTime = runTime-oldTime;
        double frequency = 1/loopTime;

        Pose2D pos = odo.getPosition();
        String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Position", data);
        String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        telemetry.addData("Velocity", velocity);
        telemetry.addData("Status", odo.getDeviceStatus());

        telemetry.addData("Pinpoint Frequency", odo.getFrequency()); //prints/gets the current refresh rate of the Pinpoint

        telemetry.addData("REV Hub Frequency: ", frequency); //prints the control system refresh rate

        telemetry.addData("Flywheel State: ", shooterStates);
        telemetry.addData("Flywheel Velocity: ", flywheel.getVelocity());
        telemetry.addData("Flywheel Target Velocity", getFlywheelTargetRPM());
        telemetry.update();
    }
    public double getRobotHeading() {
        return odo.getPosition().getHeading(AngleUnit.RADIANS);
    }

//    public Pose2D getRobotPosition() {
//        // TODO
//    }
    public void setFlywheelTargetRPM(double rpm) {
        flywheelTargetRPM = rpm;
    }

    public double getFlywheelTargetRPM() {
        return flywheelTargetRPM;
    }

    public boolean isFlywheelAtVelocity() {
        return Math.abs(flywheel.getVelocity() - flywheelTargetRPM) <= FLYWHEEL_RPM_TOLERANCE;
    }

    public double flywheelCustomPID(double targetVelocity) {
        double pid = Range.clip((targetVelocity - flywheel.getVelocity()) * PARAMS.P, -1, 1);
        return pid;
    }

    public double flywheelFeedForward(double targetVelocity, boolean isFeeding) {
        double ff =
                PARAMS.kS * Math.signum(targetVelocity) +
                        PARAMS.kV * targetVelocity +
                        (isFeeding? PARAMS.additionalFirePower: 0);

        if(voltageTimer.milliseconds() > 100){
            cachedVoltage = ExpansionHub2_VoltageSensor.getVoltage();
            voltageTimer.reset();
        }


        return ff * (PARAMS.nominalVoltage / cachedVoltage);
    }
}
