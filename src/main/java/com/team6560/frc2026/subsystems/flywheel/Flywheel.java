package com.team6560.frc2026.subsystems.flywheel;

import static com.team6560.frc2026.subsystems.flywheel.FlywheelConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase {
  /** Which control law to run. Selectable so the sim harness can compare them back to back. */
  public enum Strategy {
    /** What we shipped: 200 RPM deadband to full 12 V, otherwise Talon PID at kP 0.6. */
    LEGACY,
    /** Recommended: power-budget rate limiter, full feedforward, Talon PID at kP 2.0. */
    TUNED,
    /** Mechanical Advantage: 2x feedforward below setpoint, 1x at or above. No PID. */
    BANG_BANG
  }

  private static final double LOOP = 0.020;

  private final FlywheelIO io;
  private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

  private final Debouncer leaderDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer followerDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Alert leaderAlert = new Alert("Flywheel leader disconnected!", Alert.AlertType.kError);
  private final Alert followerAlert = new Alert("Flywheel follower disconnected!", Alert.AlertType.kError);
  private final Alert driftAlert =
      new Alert("Flywheel feedforward drifted - check for mechanical drag", Alert.AlertType.kWarning);

  private Strategy strategy = Strategy.TUNED;
  private double goalRpm = 0.0;
  private double setpointRpm = 0.0;
  private double filteredAccelRpmPerSec = 0.0;
  private boolean accelSeeded = false;

  private boolean atGoal = false;
  private boolean atSpeed = false;

  private double measuredkS = Double.NaN;
  private double measuredkV = Double.NaN;

  public Flywheel(FlywheelIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Flywheel", inputs);

    leaderAlert.set(!leaderDebounce.calculate(inputs.leaderConnected));
    followerAlert.set(!followerDebounce.calculate(inputs.followerConnected));

    if (DriverStation.isDisabled()) {
      stop();
    } else {
      runControl();
    }

    atGoal = Math.abs(setpointRpm - goalRpm) < SETPOINT_EPSILON && goalRpm > 0.0;
    atSpeed = goalRpm > 0.0 && Math.abs(inputs.wheelRpm - goalRpm) < RPM_TOLERANCE;

    Logger.recordOutput("Flywheel/Strategy", strategy);
    Logger.recordOutput("Flywheel/GoalRPM", goalRpm);
    Logger.recordOutput("Flywheel/SetpointRPM", setpointRpm);
    Logger.recordOutput("Flywheel/ErrorRPM", inputs.wheelRpm - goalRpm);
    Logger.recordOutput("Flywheel/SetpointAccelRPMps", filteredAccelRpmPerSec);
    Logger.recordOutput("Flywheel/AtGoal", atGoal);
    Logger.recordOutput("Flywheel/AtSpeed", atSpeed);
  }

  /**
   * Largest acceleration the battery and the stator cap will actually pay for at the current speed.
   *
   * <p>Electrical power in is {@code I * (I*R + backEmf)}, so a fixed watt budget is a quadratic in
   * stator current. Back-EMF gives a second, harder ceiling: at speed most of the bus is cancelled
   * out and no budget buys more current. Take whichever binds first, subtract the torque friction
   * eats, and divide by inertia.
   */
  private double maxAccelMotorRadPerSec2() {
    double vBus = inputs.busVoltage > 6.0 ? inputs.busVoltage : 12.0;
    double powerBudget = ACCEL_BUDGET_AMPS * vBus * EFFICIENCY;
    double backEmf = wheelRpmToMotorRadPerSec(setpointRpm) / GEARBOX.KvRadPerSecPerVolt;

    double budgetCurrent =
        (-backEmf + Math.sqrt(backEmf * backEmf + 4.0 * GEARBOX.rOhms * powerBudget))
            / (2.0 * GEARBOX.rOhms);
    double voltageCurrent = Math.max(0.0, (vBus - backEmf) / GEARBOX.rOhms);
    double maxStator = Math.min(Math.min(budgetCurrent, voltageCurrent), STATOR_LIMIT_AMPS * 2.0);

    double accel =
        (GEARBOX.getTorque(maxStator) - GEARBOX.getTorque(kS / GEARBOX.rOhms)) / MOTOR_MOI;
    return MathUtil.clamp(accel, 0.0, MAX_ACCEL);
  }

  private void runControl() {
    if (goalRpm <= 0.0) {
      stop();
      return;
    }

    // Walk the setpoint toward the goal at an acceleration we can actually afford, so the motor
    // controller is never handed a target it cannot reach this cycle.
    double maxStepRpm = motorRadPerSecToWheelRpm(maxAccelMotorRadPerSec2()) * LOOP;
    double errorRpm = goalRpm - setpointRpm;
    double rawAccel;
    if (Math.abs(errorRpm) <= maxStepRpm) {
      setpointRpm = goalRpm;
      rawAccel = errorRpm / LOOP;
    } else {
      setpointRpm += Math.copySign(maxStepRpm, errorRpm);
      rawAccel = Math.copySign(maxStepRpm / LOOP, errorRpm);
    }

    // The limiter's acceleration is a square wave; feeding it raw into kA would step the voltage.
    if (!accelSeeded) {
      filteredAccelRpmPerSec = rawAccel;
      accelSeeded = true;
    } else {
      filteredAccelRpmPerSec += (rawAccel - filteredAccelRpmPerSec) * LOOP / ACCEL_FILTER_TAU;
    }

    double ffSetpoint = feedforward(setpointRpm, filteredAccelRpmPerSec);
    Logger.recordOutput("Flywheel/Feedforward", ffSetpoint);

    switch (strategy) {
      case LEGACY -> {
        io.setPID(LEGACY_kP, 0.0);
        if (inputs.wheelRpm < goalRpm - LEGACY_BANGBANG_RPM) {
          io.runVolts(12.0);
        } else {
          io.runVelocity(goalRpm, feedforward(goalRpm, 0.0));
        }
      }
      case TUNED -> {
        io.setPID(kP, kD);
        io.runVelocity(setpointRpm, ffSetpoint);
      }
      case BANG_BANG -> {
        io.runVolts(inputs.wheelRpm < setpointRpm ? ffSetpoint * 2.0 : ffSetpoint);
      }
    }
  }

  private double feedforward(double wheelRpm, double wheelAccelRpmPerSec) {
    double wMotor = wheelRpmToMotorRadPerSec(wheelRpm);
    double aMotor = wheelRpmToMotorRadPerSec(wheelAccelRpmPerSec);
    return Math.signum(wMotor) * kS + kV * wMotor + kA * aMotor;
  }

  private void stop() {
    goalRpm = 0.0;
    // Re-seed from the real wheel so a re-command ramps from where it actually is, not a stale value.
    setpointRpm = inputs.wheelRpm;
    filteredAccelRpmPerSec = 0.0;
    accelSeeded = false;
    io.stop();
  }

  public void setStrategy(Strategy s) {
    strategy = s;
  }

  public Strategy getStrategy() {
    return strategy;
  }

  public double getWheelRpm() {
    return inputs.wheelRpm;
  }

  /** True once the ramp has finished. Says nothing about the encoder - see {@link #atSpeed()}. */
  public boolean atGoal() {
    return atGoal;
  }

  /** True when the wheel is measurably at speed. This is what a shot should gate on. */
  public boolean atSpeed() {
    return atSpeed;
  }

  public double getMeasuredkS() {
    return measuredkS;
  }

  public double getMeasuredkV() {
    return measuredkV;
  }

  // ---- Commands ----

  public Command runAtSpeed(DoubleSupplier wheelRpm) {
    return runEnd(() -> goalRpm = MathUtil.clamp(wheelRpm.getAsDouble(), 0.0, MAX_RPM), this::stop);
  }

  public Command idle() {
    return runAtSpeed(() -> IDLE_RPM);
  }

  public Command stopCommand() {
    return runOnce(this::stop);
  }

  /**
   * Ramps voltage slowly and least-squares fits volts against speed. The intercept is kS and the
   * slope is kV. Run it in the pit: if friction has crept up because a bearing is dragging or a
   * shroud is rubbing, the intercept moves and the alert fires.
   */
  public Command characterize() {
    List<Double> speeds = new ArrayList<>();
    List<Double> volts = new ArrayList<>();
    Timer timer = new Timer();

    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  speeds.clear();
                  volts.clear();
                  goalRpm = 0.0;
                  io.stop();
                }),
            Commands.waitSeconds(FF_START_DELAY),
            Commands.runOnce(timer::restart),
            Commands.run(
                () -> {
                  double v = timer.get() * FF_RAMP_RATE;
                  io.runVolts(v);
                  speeds.add(wheelRpmToMotorRadPerSec(inputs.wheelRpm));
                  volts.add(v);
                },
                this))
        .finallyDo(
            () -> {
              io.stop();
              int n = speeds.size();
              if (n < 10) return;
              double sx = 0, sy = 0, sxy = 0, sxx = 0;
              for (int i = 0; i < n; i++) {
                sx += speeds.get(i);
                sy += volts.get(i);
                sxy += speeds.get(i) * volts.get(i);
                sxx += speeds.get(i) * speeds.get(i);
              }
              double denom = n * sxx - sx * sx;
              if (Math.abs(denom) < 1e-9) return;
              measuredkS = (sy * sxx - sx * sxy) / denom;
              measuredkV = (n * sxy - sx * sy) / denom;

              boolean ok =
                  Math.abs(measuredkS - kS) < kS_TOLERANCE
                      && Math.abs(measuredkV - kV) < kV_TOLERANCE;
              driftAlert.set(!ok);

              Logger.recordOutput("Flywheel/Characterization/kS", measuredkS);
              Logger.recordOutput("Flywheel/Characterization/kV", measuredkV);
              Logger.recordOutput("Flywheel/Characterization/WithinTolerance", ok);
              System.out.printf(
                  "Flywheel FF: kS %.4f (config %.4f)  kV %.5f (config %.5f)  %s%n",
                  measuredkS, kS, measuredkV, kV, ok ? "OK" : "OUT OF TOLERANCE");
            });
  }
}
