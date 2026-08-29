// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.team6560.frc2026;

import com.team6560.frc2026.subsystems.flywheel.Flywheel;
import com.team6560.frc2026.subsystems.flywheel.FlywheelIOSim;
import com.team6560.frc2026.subsystems.flywheel.FlywheelIOTalonFX;
import com.team6560.frc2026.subsystems.flywheel.FlywheelSimHarness;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation.
 */
public class Robot extends LoggedRobot {

  /** Set with -Dflywheel.autorun=true to run the sim sweep headless and exit. */
  private static final boolean AUTORUN = Boolean.getBoolean("flywheel.autorun");

  /**
   * Add -Dflywheel.fast=true to free-run the loop. Much quicker, but every cycle gets stamped at
   * wall-clock time, so the log's time axis is compressed. Leave it off to get a log you can
   * actually read in AdvantageScope.
   */
  private static final boolean FAST = Boolean.getBoolean("flywheel.fast");

  private static Robot instance;
  private Command m_autonomousCommand;

  private RobotContainer m_robotContainer;
  private Timer disabledTimer;

  private Flywheel flywheel;
  private FlywheelIOSim flywheelSim;
  private FlywheelSimHarness harness;

  public Robot() {
    instance = this;

    Logger.recordMetadata("Project", "offszn_2026");
    Logger.recordMetadata("Mode", isReal() ? "REAL" : "SIM");
    if (isReal()) {
      Logger.addDataReceiver(new WPILOGWriter());
      Logger.addDataReceiver(new NT4Publisher());
    } else {
      Logger.addDataReceiver(new WPILOGWriter("logs"));
      if (!AUTORUN) {
        Logger.addDataReceiver(new NT4Publisher());
      }
    }
    Logger.start();
  }

  public static Robot getInstance() {
    return instance;
  }

  public Flywheel getFlywheel() {
    return flywheel;
  }

  @Override
  public void robotInit() {
    m_robotContainer = new RobotContainer();
    disabledTimer = new Timer();

    if (isSimulation()) {
      flywheelSim = new FlywheelIOSim();
      flywheel = new Flywheel(flywheelSim);
      harness = new FlywheelSimHarness(flywheel, flywheelSim);
      flywheel.setDefaultCommand(flywheel.runAtSpeed(() -> harness.targetRpm));
      DriverStation.silenceJoystickConnectionWarning(true);
    } else {
      flywheel = new Flywheel(new FlywheelIOTalonFX());
    }

    if (AUTORUN) {
      if (FAST) setUseTiming(false);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.setTest(false);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
    }
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();

    if (AUTORUN) {
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      harness.update();
      if (harness.isDone()) {
        System.out.print(harness.summary());
        System.out.flush();
        Logger.end();
        System.exit(0);
      }
    }
  }

  @Override
  public void disabledInit() {
    m_robotContainer.setMotorBrake(true);
    disabledTimer.reset();
    disabledTimer.start();
  }

  @Override
  public void disabledPeriodic() {
    m_robotContainer.resetLLBeforeAuto();
    if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME)) {
      m_robotContainer.setMotorBrake(false);
      disabledTimer.stop();
    }
  }

  @Override
  public void autonomousInit() {}

  @Override
  public void autonomousPeriodic() {
    SmartDashboard.putData(CommandScheduler.getInstance());
  }

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    } else {
      CommandScheduler.getInstance().cancelAll();
    }
    m_robotContainer.elevL4BeginTele();
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {}
}
