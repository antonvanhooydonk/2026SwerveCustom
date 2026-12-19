// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.shared;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;

/**
 * Utility class for creating TalonFX based motor controllers for Krakens, Talons, and Falcons. 
 */
public final class TalonFXFactory {
  // Prevent instantiation
  private TalonFXFactory() {}

  // Define the motor team container
  public record MotorPair(TalonFX leader, TalonFX follower) {}

  /**
   * Applies a TalonFX configuration to a motor with retry logic
   * @param motor The TalonFX motor
   * @param config The TalonFX configuration
   * @return True if the configuration was applied successfully, false otherwise
   */
  public static boolean applyConfig(TalonFX motor, TalonFXConfiguration config) {
    // Retry up to 5 times if the configuration fails
    StatusCode status = StatusCode.GeneralError;
    for (int i = 0; i < 5 && status != StatusCode.OK; i++) {
      status = motor.getConfigurator().apply(config, 0.25);
    }
    if (status != StatusCode.OK) {
      Utils.logError("Failed to apply configuration to TalonFX with device ID: " + motor.getDeviceID() + " after 5 attempts. Status: " + status);
    }

    // Return true if the configuration was applied successfully, false otherwise
    return status == StatusCode.OK;
  }

  /**
   * Applies ONLY the Slot0 gains to a motor, with retry logic. Unlike applyConfig(), this 
   * leaves every other setting (current limits, soft limits, MotionMagic, neutral mode, 
   * inversion) untouched. Use this for live dashboard tuning.
   * @param motor The TalonFX motor
   * @param slot0 The Slot0 gains to apply
   * @return True if the gains were applied successfully, false otherwise
   */
  public static boolean applySlot0(TalonFX motor, Slot0Configs slot0) {
    StatusCode status = StatusCode.GeneralError;
    for (int i = 0; i < 5 && status != StatusCode.OK; i++) {
      status = motor.getConfigurator().apply(slot0, 0.25);
    }
    if (status != StatusCode.OK) {
      Utils.logError("Failed to apply Slot0 gains to TalonFX with device ID: " + motor.getDeviceID() + " after 5 attempts. Status: " + status);
    }
    return status == StatusCode.OK;
  }

  /** 
   * Logs any sticky faults left from a previous run, then clears them so new ones are easy to spot.
   * @param motor The TalonFX motor
   */
  private static void logAndClearStickyFaults(TalonFX motor) {
    var faults = motor.getStickyFaultField();
    faults.waitForUpdate(0.25);                 // make sure we have a real value, not the default
    int bits = faults.getValue();
    if (bits != 0) {
      Utils.logWarning(String.format("TalonFX %d had sticky faults at boot: 0x%X", motor.getDeviceID(), bits));
    }
    motor.clearStickyFaults();
  }

  /**
   * Creates, configures & optimizes an independent TalonFX motor with the given device ID and configuration.
   * @param deviceID The CAN ID that the motor is connected to
   * @param config The TalonFX configuration to apply to the motor
   * @return A TalonFX motor with the given device ID and configuration
   */
  public static TalonFX createMotor(int deviceID, TalonFXConfiguration config) {
    return createMotor(deviceID, config, false, false);
  }

  /**
   * Creates, configures & optimizes a TalonFX motor that is part 
   * of a pair with the given device ID and configuration.
   * @param deviceID The CAN ID that the motor is connected to
   * @param config The TalonFX configuration to apply to the motor
   * @param isLeader Whether the motor is a leader (affects CAN status frame optimization)
   * @param isFollower Whether the motor is a follower (affects CAN status frame optimization)
   * @return A TalonFX motor with the given device ID and configuration
   */
  public static TalonFX createMotor(int deviceID, TalonFXConfiguration config, boolean isLeader, boolean isFollower) {
    // Create the motor
    TalonFX motor = new TalonFX(deviceID);

    // Apply the configuration to the motor
    applyConfig(motor, config);

    // Log and clear any sticky faults left from a previous run
    logAndClearStickyFaults(motor);

    // Optimize the motor's CAN status frames to reduce bus utilization
    optimize(motor, 50.0, 50.0, isLeader, isFollower);

    // Return the motor
    return motor;
  }

  /**
   * Creates, configures & optimizes a pair of TalonFX motors with the given device IDs and configuration.
   * @param leaderDeviceID The CAN ID that the leader motor is connected to
   * @param followerDeviceID The CAN ID that the follower motor is connected to
   * @param config The TalonFX configuration to apply to the motor
   * @param followerIsInverted Whether the follower motor is inverted relative to the leader motor
   * @return A pair of TalonFX motors with the given device IDs and configuration
   */
  public static MotorPair createMotorPair(
    int leaderDeviceID, 
    int followerDeviceID,
    TalonFXConfiguration config,
    boolean followerIsInverted
  ) {
    // Create the motors
    TalonFX leaderMotor = createMotor(leaderDeviceID, config, true, false);
    TalonFX followerMotor = createMotor(followerDeviceID, config, false, true);

    // Set the follower motor to follow the leader motor
    followerMotor.setControl(new Follower(
      leaderMotor.getDeviceID(),
      followerIsInverted ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned
    ));
    
    // Return the motors
    return new MotorPair(leaderMotor, followerMotor);
  }

  /**
   * Optimizes the CAN status frames for a TalonFX motor to reduce bus utilization
   * using the provided update frequencies for each status frame.
   * @param motor The TalonFX motor
   * @param velocityUpdateHz The update frequency for the velocity status frame in Hz
   * @param positionUpdateHz The update frequency for the position status frame in Hz
   * @param isLeader Whether the motor is a leader (affects CAN status frame optimization)
   * @param isFollower Whether the motor is a follower (affects CAN status frame optimization
   */
  public static void optimize(
    TalonFX motor, 
    double velocityUpdateHz, 
    double positionUpdateHz, 
    boolean isLeader, 
    boolean isFollower
  ) {
    // Check if the motor is a follower and apply the appropriate update frequencies
    if (isFollower) {
      motor.getVelocity().setUpdateFrequency(10.0);
      motor.getPosition().setUpdateFrequency(10.0);
      motor.getMotorVoltage().setUpdateFrequency(10.0);
      motor.getSupplyCurrent().setUpdateFrequency(10.0);
      motor.getDeviceTemp().setUpdateFrequency(4.0);
    }
    else {
      // Tracking signals used by followers
      if (isLeader) {
        motor.getDutyCycle().setUpdateFrequency(100.0);
        motor.getMotorVoltage().setUpdateFrequency(100.0);
        motor.getTorqueCurrent().setUpdateFrequency(100.0);
      }

      // Telemetry & homing signals
      motor.getVelocity().setUpdateFrequency(velocityUpdateHz);
      motor.getPosition().setUpdateFrequency(positionUpdateHz);
      motor.getMotorVoltage().setUpdateFrequency(10.0);
      motor.getSupplyCurrent().setUpdateFrequency(10.0);
      motor.getDeviceTemp().setUpdateFrequency(4.0);
      motor.getStatorCurrent().setUpdateFrequency(50.0); // Helpful for hard-stop homing
    }

    // Optimize the motor's CAN status frames to reduce bus utilization
    motor.optimizeBusUtilization();
  }

  /**
   * Creates a SysIdRoutine for a TalonFX motor with the given name and subsystem.
   * @param motorName The name of the motor
   * @param motor The TalonFX motor to run the SysId routine on
   * @param rampRate The voltage ramp rate, determines kS
   * @param stepVoltage The voltage steps, determines kA
   * @param timeout The routine timeout in seconds
   * @param subsystem The subsystem the motor belongs to
   * @return A SysIdRoutine for the given motor
   */
  public static SysIdRoutine createSysIdRoutine(
    String motorName,
    TalonFX motor,
    double rampRate,
    double stepVoltage,
    double timeout,
    Subsystem subsystem
  ) {
    StatusSignal<Voltage> voltage = motor.getMotorVoltage();
    StatusSignal<Angle> position = motor.getPosition();
    StatusSignal<AngularVelocity> velocity = motor.getVelocity();
    VoltageOut request = new VoltageOut(0.0).withEnableFOC(false);
    Config config = new Config(Volts.per(Second).of(rampRate), Volts.of(stepVoltage), Seconds.of(timeout));
    
    return new SysIdRoutine(
      config,
      new SysIdRoutine.Mechanism(
        volts -> motor.setControl(request.withOutput(volts.in(Volts))),
        log -> {
          BaseStatusSignal.refreshAll(voltage, position, velocity);
          log.motor(motorName)
            .voltage(Volts.of(voltage.getValueAsDouble()))
            .angularPosition(Rotations.of(position.getValueAsDouble()))
            .angularVelocity(RotationsPerSecond.of(velocity.getValueAsDouble()));
        },
        subsystem
      )
    );
  }
}
