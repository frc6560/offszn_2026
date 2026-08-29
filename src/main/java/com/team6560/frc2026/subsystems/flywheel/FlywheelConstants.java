package com.team6560.frc2026.subsystems.flywheel;

import edu.wpi.first.math.system.plant.DCMotor;

/**
 * Plant model and control gains for the shooter flywheel.
 *
 * <p>Gains here come out of the recovery study in {@code docs/flywheel-study.md}. The headline
 * results: the old kP of 0.6 gave a 208 ms closed-loop time constant on this 2-motor plant (the
 * same number on a 4-motor plant gives 67 ms), and the old 200 RPM bang-bang deadband never fired
 * because the PID already saturated the 50 A stator cap at 155 RPM of error.
 */
public final class FlywheelConstants {
  private FlywheelConstants() {}

  public static final int LEADER_ID = 19;
  public static final int FOLLOWER_ID = 20;
  public static final String CAN_BUS = "rio";
  public static final boolean LEADER_INVERTED = false;
  public static final boolean FOLLOWER_OPPOSED = true;

  /** Wheel revolutions per motor revolution. Greater than 1 means the wheel is overdriven. */
  public static final double GEAR_RATIO = 1.25;

  /** Two Kraken X60s. Non-FOC matches the measured kV of 0.117 V per motor rot/s. */
  public static final DCMotor GEARBOX = DCMotor.getKrakenX60(2);

  /** Moment of inertia of the wheel itself, kg*m^2. MEASURE THIS - see note in the study. */
  public static final double WHEEL_MOI = 0.015;

  /** Wheel inertia reflected to the motor shaft. */
  public static final double MOTOR_MOI = WHEEL_MOI * GEAR_RATIO * GEAR_RATIO;

  // ---- Feedforward (volts, motor shaft) ----
  public static final double kS = 0.15;
  /** Volts per motor rad/s. Theory is 1/Kv; keep in sync with the plant. */
  public static final double kV = 1.0 / GEARBOX.KvRadPerSecPerVolt;
  /** Volts per motor rad/s^2. Theory is R*J/Kt. */
  public static final double kA = GEARBOX.rOhms * MOTOR_MOI / GEARBOX.KtNMPerAmp;

  // ---- Feedback (Phoenix units: volts per motor rotation/sec of error) ----
  /** Retuned. The old value of 0.6 was copied from a 4-motor plant with half the resistance. */
  public static final double kP = 2.0;
  public static final double kD = 0.0;
  /** The original gain, kept so the sim harness can reproduce the old behavior. */
  public static final double LEGACY_kP = 0.6;
  /** The original bang-bang deadband in wheel RPM. Provably inert at a 50 A stator cap. */
  public static final double LEGACY_BANGBANG_RPM = 200.0;

  // ---- Current limits ----
  /** Raised from 50. The old cap bound at only 155 RPM of error, throttling every recovery. */
  public static final double STATOR_LIMIT_AMPS = 120.0;
  /** Unchanged. Protects sustained draw; the stator cap handles transients. */
  public static final double SUPPLY_LIMIT_AMPS = 50.0;

  /** Software power budget for the acceleration limiter, total across both motors. */
  public static final double ACCEL_BUDGET_AMPS = 100.0;
  public static final double EFFICIENCY = 0.8;
  /** Hard ceiling on the ramp, motor rad/s^2. */
  public static final double MAX_ACCEL = 900.0;
  /** Low-pass on the ramp's acceleration before it feeds kA, seconds. */
  public static final double ACCEL_FILTER_TAU = 0.050;

  // ---- Readiness ----
  /** Wheel RPM. A tuned PID settles under 4 RPM, so this is achievable (the old 200 was not). */
  public static final double RPM_TOLERANCE = 40.0;
  /** Wheel RPM. "The ramp finished" - only meaningful because the ramp is always feasible. */
  public static final double SETPOINT_EPSILON = 15.0;

  public static final double IDLE_RPM = 500.0;
  public static final double MAX_RPM = 5000.0;

  // ---- Characterization ----
  public static final double FF_START_DELAY = 0.5;
  public static final double FF_RAMP_RATE = 0.2;
  public static final double kS_TOLERANCE = 0.05;
  public static final double kV_TOLERANCE = 0.002;

  public static double wheelRpmToMotorRadPerSec(double wheelRpm) {
    return (wheelRpm * 2.0 * Math.PI / 60.0) / GEAR_RATIO;
  }

  public static double motorRadPerSecToWheelRpm(double motorRadPerSec) {
    return motorRadPerSec * GEAR_RATIO * 60.0 / (2.0 * Math.PI);
  }
}
