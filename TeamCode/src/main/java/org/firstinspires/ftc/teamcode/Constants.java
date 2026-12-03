package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

public final class Constants {

  // TODO: add comment
  enum IntakeStates {
    IDLE,
    INTAKING,
    OUTTAKING
  }

  // Positon of the blocker while open (unknown units)
  public static final double kBlockerOpen = 1.0;

  // Position of the blocker while closed (also unknown)
  public static final double kBlockerClosed = 0.6;

  // The power of the intake and its helper wheels when on (0 -> 1, reverse for outtaking)
  public static final double kIntakeOnPower = 1;

  // The power of the intake and its helper wheels when off (0 -> 1)
  public static final double kIntakeIdlePower = 0;

  // Used to change PID
  public static final double kPIDIncrement = 0.1;

  // What the motor does when receiving no input (Coast or Brake)
  public static final DcMotor.ZeroPowerBehavior kZeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE;

  // Minimum pressing threshold for controller bumpers and triggers
  public static final double kTriggerThreshold = 0.5;

  // The range within which the flywheel is considered at speed in RPM (+- the value)
  public static final double kFlywheelRPMTolerance = 200.0;
        
  // Multiplier applied to speed in slowmode
  public static final double kSlowMode = 0.4;

  // Default drive speed
  public static final double kDefaultSpeed = 1.0;
}
