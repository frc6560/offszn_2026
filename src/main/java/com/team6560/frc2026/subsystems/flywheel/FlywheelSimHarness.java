package com.team6560.frc2026.subsystems.flywheel;

import static com.team6560.frc2026.subsystems.flywheel.FlywheelConstants.*;

import com.team6560.frc2026.subsystems.flywheel.Flywheel.Strategy;
import java.util.ArrayList;
import java.util.Locale;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * Drives the flywheel through a scripted spin-up and a sweep of ball-strike disturbances, once per
 * control strategy, so the three laws can be compared on identical inputs. Simulation only.
 */
public class FlywheelSimHarness {
  private static final double SETPOINT = 3200.0;
  private static final double[] DROPS = {50, 150, 300, 500};
  private static final Strategy[] STRATEGIES = {Strategy.LEGACY, Strategy.TUNED, Strategy.BANG_BANG};

  private static final double SPINUP_TIME = 6.0;
  private static final double RECOVER_TIME = 1.2;
  private static final double DT = 0.020;

  public record Result(
      Strategy strategy,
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
    RECOVER,
    DONE
  }

  private final Flywheel flywheel;
  private final FlywheelIOSim sim;
  private final List<Result> results = new ArrayList<>();

  private Phase phase = Phase.SPINUP;
  private int strategyIdx = 0;
  private int dropIdx = 0;
  private double phaseTime = 0.0;
  private double spinupMeasured = Double.NaN;
  private boolean spinupCaptured = false;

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
    applyStrategy(0);
  }

  public boolean isDone() {
    return phase == Phase.DONE;
  }

  public List<Result> getResults() {
    return results;
  }

  private static double holdPower(double wheelRpm) {
    double w = wheelRpmToMotorRadPerSec(wheelRpm);
    double drag = GEARBOX.getTorque(kS / GEARBOX.rOhms) + 0.00056 * w;
    double i = drag / GEARBOX.KtNMPerAmp;
    return (w * kV + i * GEARBOX.rOhms) * i;
  }

  public void update() {
    if (phase == Phase.DONE) return;
    phaseTime += DT;
    double rpm = flywheel.getWheelRpm();

    Logger.recordOutput("Harness/Phase", phase);
    Logger.recordOutput("Harness/StrategyIndex", strategyIdx);
    Logger.recordOutput("Harness/DropIndex", dropIdx);
    Logger.recordOutput("Harness/PhaseTime", phaseTime);

    switch (phase) {
      case SPINUP -> {
        targetRpm = SETPOINT;
        // Time the very first spin-up of each strategy - this is the part the offline study
        // could not exercise, because a disturbance never moves the setpoint.
        if (!spinupCaptured && dropIdx == 0 && Math.abs(rpm - SETPOINT) < RPM_TOLERANCE) {
          spinupMeasured = phaseTime;
          spinupCaptured = true;
        }
        if (phaseTime >= SPINUP_TIME) {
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
        double err = Math.abs(rpm - SETPOINT);
        if (Double.isNaN(t40) && err <= 40.0) t40 = phaseTime;
        if (Double.isNaN(t19) && err <= 19.0) t19 = phaseTime;
        overshoot = Math.max(overshoot, rpm - SETPOINT);
        if (phaseTime > RECOVER_TIME - 0.2) {
          rippleLo = Math.min(rippleLo, rpm);
          rippleHi = Math.max(rippleHi, rpm);
        }
        if (phaseTime >= RECOVER_TIME) {
          results.add(
              new Result(
                  STRATEGIES[strategyIdx],
                  DROPS[dropIdx],
                  spinupMeasured,
                  t40,
                  t19,
                  sim.getEnergyJoules() - holdPower(SETPOINT) * RECOVER_TIME,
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
    phase = Phase.SPINUP;
    phaseTime = 0.0;
    if (dropIdx >= DROPS.length) {
      dropIdx = 0;
      strategyIdx++;
      spinupCaptured = false;
      spinupMeasured = Double.NaN;
      if (strategyIdx >= STRATEGIES.length) {
        phase = Phase.DONE;
        return;
      }
      applyStrategy(strategyIdx);
    }
  }

  /** LEGACY runs against the old 50 A/motor cap; the others get the raised 120 A/motor cap. */
  private void applyStrategy(int idx) {
    Strategy s = STRATEGIES[idx];
    flywheel.setStrategy(s);
    sim.setStatorLimitTotal(s == Strategy.LEGACY ? 100.0 : STATOR_LIMIT_AMPS * 2.0);
    sim.reset();
    targetRpm = 0.0;
  }

  public String summary() {
    StringBuilder sb = new StringBuilder();
    sb.append("\n===== FLYWHEEL SIM SWEEP  (setpoint ")
        .append((int) SETPOINT)
        .append(" RPM, wheel MOI ")
        .append(WHEEL_MOI)
        .append(" kg*m^2) =====\n");
    sb.append(
        String.format(
            Locale.ROOT,
            "%-11s %6s %8s %9s %9s %10s %9s %8s%n",
            "strategy", "drop", "spinup", "t->40rpm", "t->19rpm", "excess J", "overshoot", "ripple"));
    for (Result r : results) {
      sb.append(
          String.format(
              Locale.ROOT,
              "%-11s %6.0f %7.2fs %8s %9s %10.1f %9.1f %8.1f%n",
              r.strategy(),
              r.drop(),
              r.spinupSec(),
              Double.isNaN(r.tTo40()) ? "--" : String.format(Locale.ROOT, "%.0fms", r.tTo40() * 1000),
              Double.isNaN(r.tTo19()) ? "--" : String.format(Locale.ROOT, "%.0fms", r.tTo19() * 1000),
              r.excessJoules(),
              r.overshoot(),
              r.ripple()));
    }
    return sb.toString();
  }
}
