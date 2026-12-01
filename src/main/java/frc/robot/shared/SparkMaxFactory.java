// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.shared;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

/**
 * Utility class for creating SparkMax based motor controllers for NEOs & CIMs. 
 */
public final class SparkMaxFactory {
  // Prevent instantiation
  private SparkMaxFactory() {}

  // Define the motor team container
  public record MotorPair(SparkMax leader, SparkMax follower) {}

  /**
   * Applies a partial SparkMax configuration to a motor with retry logic.
   * This method will merge the given configuration with any existing 
   * configuration applied to the motor and persist the changes.
   * @param motor The SparkMax motor
   * @param config The SparkMax configuration
   * @return True if the configuration was applied successfully, false otherwise
   */
  public static boolean patchConfig(SparkMax motor, SparkMaxConfig config) {
    return applyConfig(motor, config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
  }

  /**
   * Applies a SparkMax configuration to a motor with retry logic.
   * This method will replace any existing configuration applied to the motor.
   * @param motor The SparkMax motor
   * @param config The SparkMax configuration
   * @return True if the configuration was applied successfully, false otherwise
   */
  public static boolean applyConfig(SparkMax motor, SparkMaxConfig config) {
    return applyConfig(motor, config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  /**
   * Applies a SparkMax configuration to a motor with retry logic.
   * @param motor The SparkMax motor
   * @param config The SparkMax configuration
   * @param resetMode The reset mode to use when applying the configuration
   * @param persistMode The persist mode to use when applying the configuration
   * @return True if the configuration was applied successfully, false otherwise
   */
  public static boolean applyConfig(
    SparkMax motor, 
    SparkMaxConfig config, 
    ResetMode resetMode, 
    PersistMode persistMode
  ) {
    // Attempt to apply the configuration to the motor up to 5 times
    REVLibError err = REVLibError.kUnknown;
    for (int i = 0; i < 5 && err != REVLibError.kOk; i++) {
      err = motor.configure(config, resetMode, persistMode);
    }
    if (err != REVLibError.kOk) {
      Utils.logError("Failed to apply configuration to SparkMax with device ID: " + motor.getDeviceId() + " after 5 attempts. Error: " + err);
    }

    // Return true if the configuration was applied successfully, false otherwise
    return err == REVLibError.kOk;
  }

  /**
   * Creates, configures & optimizes an independent non-follower SparkMax brushless 
   * motor with the given device ID and configuration.
   * @param deviceID The CAN ID of the motor
   * @param config The SparkMax configuration to apply to the motor
   * @return The SparkMax motor with the given device ID and configuration
   */
  public static SparkMax createMotor(int deviceID, SparkMaxConfig config) {
    return createMotor(deviceID, MotorType.kBrushless, config, false);
  }

  /**
   * Creates, configures & optimizes an independent non-follower SparkMax brushed 
   * motor with the given device ID and configuration.
   * @param deviceID The CAN ID of the motor
   * @param config The SparkMax configuration to apply to the motor
   * @return The SparkMax motor with the given device ID and configuration
   */
  public static SparkMax createBrushedMotor(int deviceID, SparkMaxConfig config) {
    return createMotor(deviceID, MotorType.kBrushed, config, false);
  }

  /**
   * Creates, configures & optimizes a SparkMax motor with the given device ID and configuration.
   * @param deviceID The CAN ID that the motor is connected to
   * @param motorType The type of motor (brushless or brushed)
   * @param config The SparkMax configuration to apply to the motor
   * @param isFollower Whether the motor is a follower (affects CAN status frame optimization)
   * @return A SparkMax motor with the given device ID and configuration
   */
  public static SparkMax createMotor(
    int deviceID, 
    MotorType motorType, 
    SparkMaxConfig config, 
    boolean isFollower
  ) {
    // Create the motor
    SparkMax motor = new SparkMax(deviceID, motorType);

    // Apply the configuration to the motor
    if (!applyConfig(motor, config)) {
      Utils.logError("Failed to apply configuration to SparkMax with device ID: " + deviceID);
    }

    // Optimize the motor's CAN status frames to reduce bus utilization
    optimize(motor, isFollower);

    // Return the motor
    return motor;
  }
  
  /**
   * Creates, configures & optimizes a pair of SparkMax brushless motors with the given device ID and configuration.
   * @param leaderDeviceID The CAN ID that the leader motor is connected to
   * @param followerDeviceID The CAN ID that the follower motor is connected to
   * @param config The SparkMax configuration to apply to the motor
   * @param followerIsInverted Whether the follower motor is inverted relative to the leader motor
   * @return A pair of SparkMax brushless motors with the given device IDs and configuration
   */
  public static MotorPair createMotorPair(
    int leaderDeviceID, 
    int followerDeviceID,
    SparkMaxConfig config,
    boolean followerIsInverted
  ) {
    return createMotorPair(leaderDeviceID, followerDeviceID, MotorType.kBrushless, config, followerIsInverted);
  }

  /**
   * Creates, configures & optimizes a pair of SparkMax motors with the given device IDs and configuration.
   * @param leaderDeviceID The CAN ID that the leader motor is connected to
   * @param followerDeviceID The CAN ID that the follower motor is connected to
   * @param config The SparkMax configuration to apply to the motor
   * @param followerIsInverted Whether the follower motor is inverted relative to the leader motor
   * @return A pair of SparkMax motors with the given device IDs and configuration
   */
  public static MotorPair createMotorPair(
    int leaderDeviceID, 
    int followerDeviceID,
    MotorType motorType, 
    SparkMaxConfig config,
    boolean followerIsInverted
  ) {
    // Create the leader motor
    SparkMax leaderMotor = createMotor(leaderDeviceID, motorType, config, false);

    // Create the follower motor configuration based on the leader motor configuration
    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig
      .apply(config) // copies the leader config
      .follow(leaderMotor) // sets the follower to follow the leader motor
      .inverted(followerIsInverted); // sets the follower inversion relative to the leader motor
    
    // Create the follower motor
    SparkMax followerMotor = createMotor(followerDeviceID, motorType, followerConfig, true);
    
    // Return the motors
    return new MotorPair(leaderMotor, followerMotor);
  }

  /**
   * Optimizes the CAN status frames for a SparkMax motor to reduce bus utilization
   * using a set of sensible default values.
   * @param motor The SparkMax motor
   */
  public static void optimize(SparkMax motor) {
    optimize(motor, false);
  }

  /**
   * Optimizes the CAN status frames for a SparkMax motor to reduce bus utilization
   * using a set of sensible default values.
   * @param motor The SparkMax motor
   * @param isFollower Whether the motor is a follower (affects CAN status frame optimization)
   */
  public static void optimize(SparkMax motor, boolean isFollower) {
    optimize(motor, 20, 20, isFollower);
  }

  /**
   * Optimizes the CAN status frames for a SparkMax motor to reduce bus utilization
   * using the provided update frequencies for each status frame.
   * @param motor The SparkMax motor
   * @param primaryEncoderPositionPeriodMs The update period for the primary encoder position in milliseconds
   * @param primaryEncoderVelocityPeriodMs The update period for the primary encoder velocity in milliseconds
   * @param isFollower Whether the motor is a follower (affects CAN status frame optimization
   */
  public static void optimize(
    SparkMax motor,
    int primaryEncoderPositionPeriodMs,
    int primaryEncoderVelocityPeriodMs,
    boolean isFollower
  ) {
    SparkMaxConfig signals = new SparkMaxConfig();
    
    if (isFollower) {
      signals.signals
        .primaryEncoderPositionAlwaysOn(false)
        .primaryEncoderPositionPeriodMs(200)
        .primaryEncoderVelocityAlwaysOn(false)
        .primaryEncoderVelocityPeriodMs(200)
        .externalOrAltEncoderPosition(500)
        .externalOrAltEncoderVelocity(500)
        .appliedOutputPeriodMs(500)
        .faultsPeriodMs(200)
        .analogVoltagePeriodMs(500); 
    } else {
      signals.signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs(primaryEncoderPositionPeriodMs)
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(primaryEncoderVelocityPeriodMs)
        .externalOrAltEncoderPosition(500)
        .externalOrAltEncoderVelocity(500)
        .appliedOutputPeriodMs(500)
        .faultsPeriodMs(200)
        .analogVoltagePeriodMs(500); 
    }

    // Partial patch the configuration to the motor
    patchConfig(motor, signals);
  }

  /**
   * Creates a SysIdRoutine for a SparkMax motor with the given name and subsystem.
   * @param motorName The name of the motor
   * @param motor The SparkMax motor to run the SysId routine on
   * @param rampRate The voltage ramp rate, determines kS
   * @param stepVoltage The voltage steps, determines kA
   * @param timeout The routine timeout in seconds
   * @param subsystem The subsystem the motor belongs to
   * @return A SysIdRoutine for the given motor
   */
  public static SysIdRoutine createSysIdRoutine(
    String motorName,
    SparkMax motor,
    double rampRate,
    double stepVoltage,
    double timeout,
    Subsystem subsystem
  ) {
    return new SysIdRoutine(
      new SysIdRoutine.Config(null, null, null, null),
      new SysIdRoutine.Mechanism(
        volts -> motor.setVoltage(volts),
        log -> log.motor(motorName)
          .voltage(Volts.of(motor.getAppliedOutput() * motor.getBusVoltage()))
          .angularPosition(Rotations.of(motor.getEncoder().getPosition()))
          .angularVelocity(RotationsPerSecond.of(motor.getEncoder().getVelocity() / 60.0)),
        subsystem
      )
    );
  }
}
