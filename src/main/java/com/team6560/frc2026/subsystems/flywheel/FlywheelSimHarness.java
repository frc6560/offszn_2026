package com.team6560.frc2026.subsystems.flywheel;

import static com.team6560.frc2026.subsystems.flywheel.FlywheelConstants.*;

import com.team6560.frc2026.subsystems.flywheel.Flywheel.Strategy;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.littletonrobotics.junction.Logger;

/**
 * Sweeps every control law across a grid of target speeds and disturbance sizes.
 *
 * <p>Target speed matters independently of drop size: back-EMF rises with speed, so the voltage
 * headroom left to recover with shrinks as the target goes up. Simulation only.
 */
public class FlywheelSimHarness {
  private static final double[] SETPOINTS = {1600, 2400, 3200, 4000};
  private static final double[] DROPS = {50, 150, 300, 500};
  private static final Strategy[] STRATEGIES = {Strategy.LEGACY, Strategy.TUNED, Strategy.BANG_BANG};

  private static final double MAX_SPINUP = 12.0;
  private static final double SETTLE_TIME = 0.4;
  private static final double RECOVER_TIME = 1.2;
  private static final double DT = 0.020;

  public record Result(
      Strategy strategy,
      double setpoint,
      double drop,
      double spinupSec,
      double tTo40,
      double tTo19,
      double excessJoules,
      double overshoot,
      double peakStator,
      double ripple) {}

  private enum Phase {
    SPINUP,
    SETTLE,
    RECOVER,
    DONE
  }

  private final Flywheel flywheel;
  private final FlywheelIOSim sim;
  private final List<Result> results = new ArrayList<>();

  private Phase phase = Phase.SPINUP;
  private int strategyIdx = 0;
  private int setpointIdx = 0;
  private int dropIdx = 0;
  private double phaseTime = 0.0;
  private double spinupMeasured = Double.NaN;

  private double t40 = Double.NaN;
  private double t19 = Double.NaN;
  private double overshoot = 0.0;
  private double peakStator = 0.0;
  private double rippleLo = Double.MAX_VALUE;
  private double rippleHi = -Double.MAX_VALUE;

  public double targetRpm = 0.0;

  public FlywheelSimHarness(Flywheel flywheel, FlywheelIOSim sim) {
    this.flywheel = flywheel;
    this.sim = sim;
    beginSetpoint();
  }

  public boolean isDone() {
    return phase == Phase.DONE;
  }

  public List<Result> getResults() {
    return results;
  }

  private double setpoint() {
    return SETPOINTS[setpointIdx];
  }

  /** Electrical power needed just to hold speed, so recovery cost can be reported net of it. */
  private static double holdPower(double wheelRpm) {
    double w = wheelRpmToMotorRadPerSec(wheelRpm);
    double drag = GEARBOX.getTorque(kS / GEARBOX.rOhms) + 0.00056 * w;
    double i = drag / GEARBOX.KtNMPerAmp;
    return (w * kV + i * GEARBOX.rOhms) * i;
  }

  /** LEGACY runs against the old 50 A/motor cap; the others get the raised 120 A/motor cap. */
  private void beginSetpoint() {
    Strategy s = STRATEGIES[strategyIdx];
    flywheel.setStrategy(s);
    sim.setStatorLimitTotal(s == Strategy.LEGACY ? 100.0 : STATOR_LIMIT_AMPS * 2.0);
    sim.reset();
    targetRpm = 0.0;
    spinupMeasured = Double.NaN;
    dropIdx = 0;
    phase = Phase.SPINUP;
    phaseTime = 0.0;
  }

  public void update() {
    if (phase == Phase.DONE) return;
    phaseTime += DT;
    double rpm = flywheel.getWheelRpm();

    Logger.recordOutput("Harness/Phase", phase);
    Logger.recordOutput("Harness/StrategyIndex", strategyIdx);
    Logger.recordOutput("Harness/SetpointIndex", setpointIdx);
    Logger.recordOutput("Harness/DropIndex", dropIdx);
    Logger.recordOutput("Harness/TargetRPM", targetRpm);

    switch (phase) {
      case SPINUP -> {
        targetRpm = setpoint();
        // Always measured from rest, so it is comparable across strategies and targets.
        if (Math.abs(rpm - setpoint()) < RPM_TOLERANCE) {
          spinupMeasured = phaseTime;
          phase = Phase.SETTLE;
          phaseTime = 0.0;
        } else if (phaseTime >= MAX_SPINUP) {
          spinupMeasured = Double.NaN; // never got there
          phase = Phase.SETTLE;
          phaseTime = 0.0;
        }
      }
      case SETTLE -> {
        targetRpm = setpoint();
        if (phaseTime >= SETTLE_TIME) {
          sim.applyDisturbance(DROPS[dropIdx]);
          sim.resetEnergy();
          phase = Phase.RECOVER;
          phaseTime = 0.0;
          t40 = Double.NaN;
          t19 = Double.NaN;
          overshoot = 0.0;
          peakStator = 0.0;
          rippleLo = Double.MAX_VALUE;
          rippleHi = -Double.MAX_VALUE;
        }
      }
      case RECOVER -> {
        double err = Math.abs(rpm - setpoint());
        if (Double.isNaN(t40) && err <= 40.0) t40 = phaseTime;
        if (Double.isNaN(t19) && err <= 19.0) t19 = phaseTime;
        overshoot = Math.max(overshoot, rpm - setpoint());
        if (phaseTime > RECOVER_TIME - 0.2) {
          rippleLo = Math.min(rippleLo, rpm);
          rippleHi = Math.max(rippleHi, rpm);
        }
        if (phaseTime >= RECOVER_TIME) {
          results.add(
              new Result(
                  STRATEGIES[strategyIdx],
                  setpoint(),
                  DROPS[dropIdx],
                  spinupMeasured,
                  t40,
                  t19,
                  sim.getEnergyJoules() - holdPower(setpoint()) * RECOVER_TIME,
                  overshoot,
                  peakStator,
                  rippleHi - rippleLo));
          advance();
        }
      }
      default -> {}
    }
    peakStator = Math.max(peakStator, Math.abs(sim.getStatorCurrent()));
  }

  private void advance() {
    dropIdx++;
    if (dropIdx < DROPS.length) {
      // Wheel is already at speed; no need to spin up again for the next drop.
      phase = Phase.SETTLE;
      phaseTime = 0.0;
      return;
    }
    setpointIdx++;
    if (setpointIdx >= SETPOINTS.length) {
      setpointIdx = 0;
      strategyIdx++;
      if (strategyIdx >= STRATEGIES.length) {
        phase = Phase.DONE;
        return;
      }
    }
    beginSetpoint();
  }

  public String summary() {
    StringBuilder sb = new StringBuilder();
    sb.append(
        String.format(
            Locale.ROOT,
            "%n===== FLYWHEEL SIM SWEEP  (wheel MOI %.3f kg*m^2) =====%n",
            WHEEL_MOI));

    for (double sp : SETPOINTS) {
      sb.append(String.format(Locale.ROOT, "%n--- target %.0f RPM", sp));
      for (Strategy st : STRATEGIES) {
        results.stream()
            .filter(r -> r.setpoint() == sp && r.strategy() == st)
            .findFirst()
            .ifPresent(
                r ->
                    sb.append(
                        String.format(
                            Locale.ROOT,
                            "   %s spin-up %s",
                            st,
                            Double.isNaN(r.spinupSec())
                                ? ">12s"
                                : String.format(Locale.ROOT, "%.2fs", r.spinupSec()))));
      }
      sb.append(String.format(Locale.ROOT, " ---%n"));
      sb.append(
          String.format(
              Locale.ROOT,
              "%-11s %6s %9s %9s %9s %10s %8s%n",
              "strategy", "drop", "t->40rpm", "t->19rpm", "excess J", "overshoot", "ripple"));
      for (Result r : results) {
        if (r.setpoint() != sp) continue;
        sb.append(
            String.format(
                Locale.ROOT,
                "%-11s %6.0f %9s %9s %9.1f %10.1f %8.1f%n",
                r.strategy(),
                r.drop(),
                Double.isNaN(r.tTo40()) ? "--" : String.format(Locale.ROOT, "%.0fms", r.tTo40() * 1000),
                Double.isNaN(r.tTo19()) ? "--" : String.format(Locale.ROOT, "%.0fms", r.tTo19() * 1000),
                r.excessJoules(),
                r.overshoot(),
                r.ripple()));
      }
    }
    return sb.toString();
  }
}
