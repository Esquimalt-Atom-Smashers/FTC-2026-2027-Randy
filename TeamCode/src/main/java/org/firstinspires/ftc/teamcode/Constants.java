package org.firstinspires.ftc.teamcode;

public final class Constants {
  
  // Positon of the blocker while open (unknown units)
  public final double kOpenBlocker = 1.0;

  // Position of the blocker while closed (also unknown)
  public final double kClosedBlocker = 0.6;

  // Shooter PID values
  public final double kP = 170;
  public final double kI = 0.0;
  public final double kD = 0.0;
  public final double kF = 11.3;
  
  // Used to change PID
  public final double kPIDIncrement = 0.1;

  // What the motor does when recieving no input (Coast or Brake)
  public final DcMotor.ZeroPowerBehavior kZeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE;

  // Minimum pressing threshold for controller bumpers and triggers
  public final double kTriggerThreshold = 0.5;

  // The range within which the flywheel is considered at speed in RPM (+- the value)
  public final double kFlywheelRPMTolerance = 200.0;
        
  // Multiplier applied to speed in slowmode
  public final double kSlowMode = 0.4;

  // Default drive speed
  public final double kDefaultSpeed = 1.0;
}
