package com.team6560.frc2026.subsystems.flywheel;

import static com.team6560.frc2026.subsystems.flywheel.FlywheelConstants.*;

/**
 * Physics model of the flywheel, mirroring the offline study.
 *
 * <p>Deliberately not {@code DCMotorSim}: that model has no stator or supply current limit and no
 * battery sag, and those are exactly what decide this comparison. Runs the motor controller's inner
 * loop at 1 kHz inside a 20 ms robot cycle, like the real Talon does.
 */
public class FlywheelIOSim implements FlywheelIO {
  private static final double SUB_DT = 0.0002;
  private static final double V_OC = 12.6;
  private static final double R_BATT = 0.020;
  private static final double TAU_COULOMB = GEARBOX.getTorque(kS / GEARBOX.rOhms);
  private static final double B_VISCOUS = 0.00056;
  private static final double SUPPLY_TOTAL = SUPPLY_LIMIT_AMPS * 2.0;

  /** Total across both motors. Settable so the harness can reproduce the old 50 A/motor cap. */
  private double statorTotal = STATOR_LIMIT_AMPS * 2.0;

  private enum Mode {
    COAST,
    VOLTAGE,
    VELOCITY
  }

  private Mode mode = Mode.COAST;
  private double cmdVolts = 0.0;
  private double cmdMotorRotPerSec = 0.0;
  private double cmdFf = 0.0;
  private double simkP = kP;
  private double simkD = kD;

  private double motorRadPerSec = 0.0;
  private double busVoltage = V_OC;
  private double lastSupplyCurrent = 0.0;
  private double appliedVolts = 0.0;
  private double statorCurrent = 0.0;
  private double energyJoules = 0.0;

  /** Knock the wheel down, the way a game piece would. Simulation only. */
  public void applyDisturbance(double wheelRpmDrop) {
    motorRadPerSec = Math.max(0.0, motorRadPerSec - wheelRpmToMotorRadPerSec(wheelRpmDrop));
  }

  /** Total stator limit across both motors. */
  public void setStatorLimitTotal(double amps) {
    statorTotal = amps;
  }

  /** Zero the wheel, so each strategy starts its spin-up from rest. */
  public void reset() {
    motorRadPerSec = 0.0;
    lastSupplyCurrent = 0.0;
    appliedVolts = 0.0;
    statorCurrent = 0.0;
    energyJoules = 0.0;
  }

  public double getStatorCurrent() {
    return statorCurrent;
  }

  public double getEnergyJoules() {
    return energyJoules;
  }

  public void resetEnergy() {
    energyJoules = 0.0;
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    int subSteps = (int) Math.round(0.020 / SUB_DT);
    int perControllerTick = (int) Math.round(0.001 / SUB_DT);
    double requested = 0.0;

    for (int i = 0; i < subSteps; i++) {
      if (i % perControllerTick == 0) requested = requestedVolts();
      step(requested);
    }

    inputs.leaderConnected = true;
    inputs.followerConnected = true;
    inputs.motorRadPerSec = motorRadPerSec;
    inputs.wheelRpm = motorRadPerSecToWheelRpm(motorRadPerSec);
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = statorCurrent;
    inputs.supplyCurrentAmps = lastSupplyCurrent;
    inputs.busVoltage = busVoltage;
    inputs.leaderTempC = 25.0;
    inputs.followerTempC = 25.0;
  }

  private double requestedVolts() {
    return switch (mode) {
      case COAST -> 0.0;
      case VOLTAGE -> cmdVolts;
        // Phoenix VelocityVoltage: gains are volts per motor rotation/sec of error.
      case VELOCITY -> cmdFf + simkP * (cmdMotorRotPerSec - motorRadPerSec / (2.0 * Math.PI));
    };
  }

  private void step(double vReq) {
    busVoltage = V_OC - lastSupplyCurrent * R_BATT;

    if (mode == Mode.COAST) {
      appliedVolts = 0.0;
      statorCurrent = 0.0;
      lastSupplyCurrent = 0.0;
    } else {
      double v = Math.max(-busVoltage, Math.min(busVoltage, vReq));
      double backEmf = motorRadPerSec * kV;
      double i = (v - backEmf) / GEARBOX.rOhms;

      if (Math.abs(i) > statorTotal) {
        i = Math.copySign(statorTotal, i);
        v = backEmf + i * GEARBOX.rOhms;
      }
      // Supply current is stator current scaled by duty. Solve R*i^2 + backEmf*i = limit*bus.
      double supply = i * v / busVoltage;
      if (supply > SUPPLY_TOTAL) {
        double disc = backEmf * backEmf + 4.0 * GEARBOX.rOhms * SUPPLY_TOTAL * busVoltage;
        i = (-backEmf + Math.sqrt(disc)) / (2.0 * GEARBOX.rOhms);
        v = backEmf + i * GEARBOX.rOhms;
        supply = i * v / busVoltage;
      }
      appliedVolts = v;
      statorCurrent = i;
      lastSupplyCurrent = supply;
      energyJoules += v * i * SUB_DT;
    }

    double drag =
        (Math.abs(motorRadPerSec) > 1e-3 ? Math.copySign(TAU_COULOMB, motorRadPerSec) : 0.0)
            + B_VISCOUS * motorRadPerSec;
    double netTorque = GEARBOX.getTorque(statorCurrent) - drag;
    motorRadPerSec += (netTorque / MOTOR_MOI) * SUB_DT;
    if (motorRadPerSec < 0.0 && mode == Mode.COAST) motorRadPerSec = 0.0;
  }

  @Override
  public void runVelocity(double wheelRpm, double ffVolts) {
    mode = Mode.VELOCITY;
    cmdMotorRotPerSec = (wheelRpm / 60.0) / GEAR_RATIO;
    cmdFf = ffVolts;
  }

  @Override
  public void runVolts(double volts) {
    mode = Mode.VOLTAGE;
    cmdVolts = volts;
  }

  @Override
  public void stop() {
    mode = Mode.COAST;
  }

  @Override
  public void setPID(double p, double d) {
    simkP = p;
    simkD = d;
  }
}
