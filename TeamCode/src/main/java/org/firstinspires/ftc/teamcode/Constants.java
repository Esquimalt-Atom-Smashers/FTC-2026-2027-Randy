package org.firstinspires.ftc.teamcode;

public final class Constants {

  // TODO: add comment
  public enum IntakeStates {
    IDLE,
    INTAKING,
    OUTTAKING
  }

  // TODO: add comment
  public enum ShooterStates {
    IDLE,
    SHOOTING,
    REVERSING,
    CHARGING
  }
  public static final double POLLONATOR_DOWN = 0.0;
  public static final double POLLONATOR_UP = 0.41;

  public static final double TURRET_STARTING_POSITION = 0.0;

  public static final double TURRET_RANGE = 90;

  // Positon of the blocker while open (unknown units)
  public static final double BLOCKER_OPEN_POSITION = 1.0;
  // Position of the blocker while closed (unknown units)
  public static final double BLOCKER_CLOSED_POSITION = 0.6;

  // The power of the intake and its helper wheels when intaking balls
  public static final double INTAKING_POWER = 1.0;
  // The power of the intake and its helper wheels when outtaking balls
  public static final double OUTTAKING_POWER = -1.0;
  // The power of the intake and its helper wheels when off
  public static final double INTAKE_IDLE_POWER = 0.0;

  // Kicker power when feeding balls to shooter
  public static final double KICKER_POWER_SHOOTING = -0.7;
  // Kicker power when reversed
  public static final double KICKER_POWER_REVERSE = 0.7;
  // Kicker power when idle
  public static final double KICKER_POWER_IDLE = 0.0;
  // If it has been more than KICKER_TIMEOUT_SECONDS since the blocker was open, turn off the kicker (To prevent jamming)
  public static final double KICKER_TIMEOUT_SECONDS = 1.0;

  // Transfer power when transferring balls into the shooter
  public static final double TRANSFER_IN_POWER = -1.0;
  // Transfer power when transferring balls out of the shooter
  public static final double TRANSFER_OUT_POWER = 1.0;
  // Transfer power when idle
  public static final double TRANSFER_IDLE_POWER = 0.0;

  // Used to change PID
  public static final double PID_INCREMENT = 0.1;

  // Minimum pressing threshold for controller bumpers and triggers
  public static final double TRIGGER_THRESHOLD = 0.5;

  // The range within which the flywheel is considered at speed in RPM (+- the value)
  public static final double FLYWHEEL_RPM_TOLERANCE = 200.0;
  // The default target flywheel velocity
  public static final double DEFAULT_FLYWHEEL_TARGET_RPM = 1570.0;
  // The idle target flywheel velocity
  public static final double IDLE_FLYWHEEL_TARGET_RPM = 0;

  // Flywheel PID
  public static final double flywheelP = 160.0;
  public static final double flywheelI = 0.0;
  public static final double flywheelD = 0.0;
  public static final double flywheelF = 11.3;

  // Slow mode drive speed multiplier
  public static final double SLOW_MODE_DRIVE_SPEED = 0.4;
  // Default drive speed multiplier
  public static final double DEFAULT_DRIVE_SPEED = 1.0;
}