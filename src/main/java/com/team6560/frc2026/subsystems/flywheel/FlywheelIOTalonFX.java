package com.team6560.frc2026.subsystems.flywheel;

import static com.team6560.frc2026.subsystems.flywheel.FlywheelConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class FlywheelIOTalonFX implements FlywheelIO {
  private static final CANBus BUS = new CANBus(CAN_BUS);
  private final TalonFX leader = new TalonFX(LEADER_ID, BUS);
  private final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

  // Feedforward is computed in Java so it stays visible in the logs; the Talon only closes on kP/kD.
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final CoastOut coastRequest = new CoastOut();

  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Voltage> supplyVoltage;
  private final StatusSignal<Temperature> leaderTemp;
  private final StatusSignal<AngularVelocity> followerVelocity;
  private final StatusSignal<Temperature> followerTemp;

  private double lastkP = Double.NaN;
  private double lastkD = Double.NaN;

  public FlywheelIOTalonFX() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0.kP = kP;
    config.Slot0.kI = 0.0;
    config.Slot0.kD = kD;
    // kS/kV intentionally left at zero here - Java supplies them as arbitrary feedforward.
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted =
        LEADER_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT_AMPS;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT_AMPS;
    config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.0;
    tryUntilOk(() -> leader.getConfigurator().apply(config));

    TalonFXConfiguration followerConfig = new TalonFXConfiguration();
    followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    followerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    followerConfig.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT_AMPS;
    followerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    followerConfig.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT_AMPS;
    tryUntilOk(() -> follower.getConfigurator().apply(followerConfig));
    follower.setControl(
        new Follower(
            leader.getDeviceID(),
            FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    velocity = leader.getVelocity();
    appliedVolts = leader.getMotorVoltage();
    statorCurrent = leader.getStatorCurrent();
    supplyCurrent = leader.getSupplyCurrent();
    supplyVoltage = leader.getSupplyVoltage();
    leaderTemp = leader.getDeviceTemp();
    followerVelocity = follower.getVelocity();
    followerTemp = follower.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0,
        velocity,
        appliedVolts,
        statorCurrent,
        supplyCurrent,
        supplyVoltage,
        leaderTemp,
        followerVelocity,
        followerTemp);
    leader.optimizeBusUtilization();
    follower.optimizeBusUtilization();
  }

  private static void tryUntilOk(java.util.function.Supplier<com.ctre.phoenix6.StatusCode> op) {
    for (int i = 0; i < 5; i++) {
      if (op.get().isOK()) return;
    }
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.leaderConnected =
        BaseStatusSignal.refreshAll(
                velocity, appliedVolts, statorCurrent, supplyCurrent, supplyVoltage, leaderTemp)
            .isOK();
    inputs.followerConnected = BaseStatusSignal.refreshAll(followerVelocity, followerTemp).isOK();

    double motorRotPerSec = velocity.getValueAsDouble();
    inputs.wheelRpm = motorRotPerSec * GEAR_RATIO * 60.0;
    inputs.motorRadPerSec = motorRotPerSec * 2.0 * Math.PI;
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.busVoltage = supplyVoltage.getValueAsDouble();
    inputs.leaderTempC = leaderTemp.getValueAsDouble();
    inputs.followerTempC = followerTemp.getValueAsDouble();
  }

  @Override
  public void runVelocity(double wheelRpm, double ffVolts) {
    leader.setControl(
        velocityRequest.withVelocity((wheelRpm / 60.0) / GEAR_RATIO).withFeedForward(ffVolts));
  }

  @Override
  public void runVolts(double volts) {
    leader.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void stop() {
    leader.setControl(coastRequest);
  }

  @Override
  public void setPID(double p, double d) {
    if (p == lastkP && d == lastkD) return;
    lastkP = p;
    lastkD = d;
    tryUntilOk(() -> leader.getConfigurator().apply(new Slot0Configs().withKP(p).withKD(d)));
  }
}
