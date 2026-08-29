package com.team6560.frc2026.subsystems.flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelIO {
  @AutoLog
  class FlywheelIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public double wheelRpm = 0.0;
    public double motorRadPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double busVoltage = 12.0;
    public double leaderTempC = 0.0;
    public double followerTempC = 0.0;
  }

  default void updateInputs(FlywheelIOInputs inputs) {}

  /**
   * Closed-loop velocity on the motor controller with a feedforward voltage computed in Java.
   *
   * @param wheelRpm target wheel speed
   * @param ffVolts feedforward to add on top of the controller's output
   */
  default void runVelocity(double wheelRpm, double ffVolts) {}

  /** Open-loop voltage. Used by bang-bang and by characterization. */
  default void runVolts(double volts) {}

  /** Coast. Never brake a flywheel. */
  default void stop() {}

  /** Push gains at runtime so they can be tuned without a redeploy. */
  default void setPID(double kP, double kD) {}
}
