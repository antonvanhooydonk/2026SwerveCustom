// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import frc.robot.Constants.USBConstants;

public class Robot extends TimedRobot {
  private final RobotContainer m_robotContainer;
  private Command m_autonomousCommand;

  private final Alert driverControllerAlert = new Alert(
    "Driver controller (port " + USBConstants.kDriverPort + ") is disconnected!", 
    AlertType.kError
  );

  // Debounce so a momentary USB blip doesn't flash the alert
  private final Debouncer driverDisconnectDebouncer = new Debouncer(0.25, DebounceType.kRising);

  public Robot() {
    // Start WPILib data logging (writes .wpilog to the roboRIO, or USB stick if present)
    // Ensure a FAT32 USB stick is inserted into the roboRIO before booting to log to 
    // USB instead of filling up the roboRIO's storage.
    // DataLogManager.start();

    // Also log DriverStation control/joystick data and console output
    // DriverStation.startDataLog(DataLogManager.getLog());

    // Instantiate our RobotContainer. This will perform all our button bindings, 
    // and put our autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // Runs the Scheduler. This is responsible for polling buttons, adding newly-scheduled commands, 
    // running already-scheduled commands, removing finished or interrupted commands, and running 
    // subsystem periodic() methods. This must be called from the robot's periodic block in order 
    // for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();

    // Show an alert whenever the driver controller is not connected
    driverControllerAlert.set(driverDisconnectDebouncer.calculate(
      RobotBase.isReal() && 
      DriverStation.isFMSAttached() && 
      !DriverStation.isJoystickConnected(USBConstants.kDriverPort)
    ));
  }

  @Override
  public void simulationPeriodic() {}

  @Override
  public void disabledInit() {
    // Initialize for post match state
    m_robotContainer.disabledInit();
  }

  @Override
  public void disabledPeriodic() {
    // Update the dashboard with the current auto starting pose
    m_robotContainer.disabledPeriodic();
  }

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    // Initialize autonomous mode for all subsystems
    m_robotContainer.autonomousInit();

    // Schedule the autonomous command
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {
    // If an autonomous command is running, cancel it now
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopInit() {
    // Initialize teleop mode for all subsystems
    m_robotContainer.teleopInit();
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
