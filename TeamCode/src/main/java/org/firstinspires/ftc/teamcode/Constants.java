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

  public final DcMotor.ZeroPowerBehavior kZeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE;
}
