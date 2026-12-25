// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Newtons;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.sim.SparkMaxSim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Force;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.shared.AbsoluteEncoder;
import frc.robot.shared.Conversions;
import frc.robot.shared.SparkMaxFactory;
import frc.robot.shared.TalonFXFactory;
import frc.robot.shared.Utils;

/**
 * Represents a single swerve drive module with a Kraken x60 drive motor
 * and a Neo steering motor with a ThriftyBot absolute encoder attached.
 */
public class DriveModule implements Sendable {
  // Hardware
  private final TalonFX driveMotor;
  private final SparkMax steerMotor;
  private final AbsoluteEncoder absoluteEncoder;

  // Controllers
  private final SparkClosedLoopController steerPIDController;
  private final RelativeEncoder steerEncoder;
  private final VelocityVoltage driveVelocityRequest;
  private final VoltageOut driveVoltageRequest;

  // Module configuration
  private final int driveMotorID;
  private final int steerMotorID;
  private final boolean driveMotorInverted;
  private final boolean steerMotorInverted;
  private final int absoluteEncoderID;
  private final double absoluteEncoderOffsetRadians;
  private final boolean absoluteEncoderInverted;
  private final String moduleName;

  // Cached state & position for optimization
  private SwerveModuleState cachedState;
  private SwerveModulePosition cachedPosition;

  // Target state (used for telemetry only)
  private SwerveModuleState targetState;

  // Simulation objects (null on a real robot)
  private TalonFXSimState driveMotorSim;   // lets us feed the Kraken's simulated rotor state
  private SparkMaxSim steerMotorSim;       // lets us feed the NEO's simulated encoder state
  private DCMotorSim driveWheelSim;        // physics of the drive wheel
  private DCMotorSim steerAssemblySim;        // physics of the steering assembly

  // Counters for encoder drift detection
  private int driftLoops = 0;
  private int resyncCount = 0;

  // Status signals for drive motor telemetry
  private final StatusSignal<Angle> drivePosition;
  private final StatusSignal<AngularVelocity> driveVelocity;
  private final StatusSignal<Voltage> driveMotorVoltage;
  private final StatusSignal<Current> driveSupplyCurrent;
  private final StatusSignal<Temperature> driveTemp;

  /**
   * Construct a SwerveModule with the given parameters
   * @param moduleName Name of the module for debugging
   * @param driveMotorID CAN ID of the drive motor
   * @param steerMotorID CAN ID of the steering motor
   * @param driveMotorInverted Indicates that the drive motor is inverted
   * @param steerMotorInverted Indicates that the steer motor is inverted
   * @param absoluteEncoderID Analog ID of the absolute encoder
   * @param absoluteEncoderOffsetRadians Offset angle in radians for the absolute encoder
   * @param absoluteEncoderInverted Indicates that the absolute encoder is inverted
   */
  public DriveModule(
    String moduleName,
    int driveMotorID,
    int steerMotorID,
    boolean driveMotorInverted,
    boolean steerMotorInverted,
    int absoluteEncoderID,
    double absoluteEncoderOffsetRadians,
    boolean absoluteEncoderInverted
  ) {
    // Cache module info
    this.moduleName = moduleName;
    this.driveMotorID = driveMotorID;
    this.steerMotorID = steerMotorID;
    this.driveMotorInverted = driveMotorInverted;
    this.steerMotorInverted = steerMotorInverted;
    this.absoluteEncoderID = absoluteEncoderID;
    this.absoluteEncoderOffsetRadians = absoluteEncoderOffsetRadians;
    this.absoluteEncoderInverted = absoluteEncoderInverted;

    // Initialize the drive motor
    driveMotor = TalonFXFactory.createMotor(this.driveMotorID, getDriveMotorConfig());

    // Increase the drive motor's refresh rate
    TalonFXFactory.optimize(driveMotor, 100, 100, false, false);

    // Initialize the steering motor
    steerMotor = SparkMaxFactory.createMotor(this.steerMotorID, getSteerMotorConfig());

    // Initialize the absolute encoder
    absoluteEncoder = new AbsoluteEncoder(
      this.absoluteEncoderID, 
      this.absoluteEncoderOffsetRadians, 
      this.absoluteEncoderInverted,
      this.moduleName
    );

    // Initialize the drive velocity request
    driveVelocityRequest = new VelocityVoltage(0)
      .withSlot(0)
      .withEnableFOC(false);

    // Initialize the drive voltage request
    driveVoltageRequest = new VoltageOut(0).withEnableFOC(false);

    // Initialize drive motor status signals
    drivePosition = driveMotor.getPosition();
    driveVelocity = driveMotor.getVelocity();
    driveMotorVoltage = driveMotor.getMotorVoltage();
    driveSupplyCurrent = driveMotor.getSupplyCurrent();
    driveTemp = driveMotor.getDeviceTemp();

    // Get the steering motor's onboard PID controller
    steerPIDController = steerMotor.getClosedLoopController();

    // Get the steering motor's relative encoder
    steerEncoder = steerMotor.getEncoder();

    // Reset encoders (do this after getting the encoder)
    resetEncoders();

    // Initialize cached state & position
    targetState = new SwerveModuleState(0.0, Rotation2d.kZero);
    cachedState = new SwerveModuleState(0.0, Rotation2d.kZero);
    cachedPosition = new SwerveModulePosition(0.0, Rotation2d.kZero);

    // Initialize simulation if running in simulation mode
    initSimulation();

    // Initialize dashboard values
    SmartDashboard.putData("Drive/Modules/" + this.moduleName, this);

    // Output initialization progress
    Utils.logInfo(this.moduleName + " swerve module initialized");
  }

  /**
   * Gets the Kraken x60 drive motor configuration.
   */
  private TalonFXConfiguration getDriveMotorConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    // Motor outputs
    config.MotorOutput
      .withDutyCycleNeutralDeadband(0.001)  // 0.1% deadband (tight control)
      .withNeutralMode(NeutralModeValue.Brake)
      .withInverted(driveMotorInverted 
        ? InvertedValue.Clockwise_Positive 
        : InvertedValue.CounterClockwise_Positive
      );
    
    // Current limits (hardcoded here for safety)
    config.CurrentLimits
      .withSupplyCurrentLimitEnable(true)
      .withSupplyCurrentLimit(40)          // never above the fuse
      .withSupplyCurrentLowerLimit(30)     // sustained draw, leaves margin on the fuse
      .withSupplyCurrentLowerTime(0.5)     // time allowed at 40A before dropping to 30A
      .withStatorCurrentLimitEnable(true)
      .withStatorCurrentLimit(60);         // traction-bound torque

    // Voltage compensation
    config.Voltage
      .withPeakForwardVoltage(12)            // Max voltage when running motor forward
      .withPeakReverseVoltage(-12)           // Max voltage when running motor in reverse
      .withSupplyVoltageTimeConstant(0.02);  // Voltage filter time constant in seconds

    // Velocity PID (runs on onboard motor controller, tunable in constants)
    config.Slot0
      .withKP(DriveConstants.kDriveKP)      // Proportional gain
      .withKI(DriveConstants.kDriveKI)      // Integral gain
      .withKD(DriveConstants.kDriveKD)      // Derivative gain
      .withKS(DriveConstants.kDriveKS)      // Static feedforward
      .withKV(DriveConstants.kDriveKV)      // Velocity feedforward
      .withKA(DriveConstants.kDriveKA);     // Acceleration feedforward

    // Closed-loop ramping (prevents wheel slip and reduces current spikes)
    config.ClosedLoopRamps
      .withVoltageClosedLoopRampPeriod(DriveConstants.kDriveClosedLoopRampSeconds);
    
    // return the configuration
    return config;
  }

  /**
   * Gets the Neo steering motor configuration.
   */
  private SparkMaxConfig getSteerMotorConfig() {
    SparkMaxConfig config = new SparkMaxConfig();

    // Basic motor configuration (hardcoded here for safety)
    config
      .idleMode(IdleMode.kBrake)      // Brake mode for better control
      .inverted(steerMotorInverted)   // Set motor inversion
      .smartCurrentLimit(20)          // Continuous current limit in Amps
      .secondaryCurrentLimit(25)      // Cut power at 25A to prevent overheating
      .voltageCompensation(12.0)      // Enable voltage compensation at 12V
      .closedLoopRampRate(DriveConstants.kSteerClosedLoopRampSeconds);  // Ramp rate in seconds from 0 to full output

    // Closed-loop PID configuration (gains are tunable in constants)
    config.closedLoop
      .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      .outputRange(-1.0, 1.0)
      .positionWrappingEnabled(true)      
      .positionWrappingInputRange(
        -DriveConstants.kSteerGearRatio / 2.0, 
         DriveConstants.kSteerGearRatio / 2.0
      )
      .p(DriveConstants.kSteerKP)
      .i(DriveConstants.kSteerKI)
      .d(DriveConstants.kSteerKD);
      // .feedForward
      //   .kS(DriveConstants.kSteerKS)
      //   .kV(DriveConstants.kSteerKV)
      //   .kA(DriveConstants.kSteerKA);

    // return the configuration
    return config;
  }

  /**
   * Called by the drive subsystem's periodic() method
   */
  public void periodic() {
    // Get the current steer angle once each periodic (shared by state and position)
    Rotation2d currentAngle = Rotation2d.fromRadians(getSteerAngleRadians());

    // Refresh the drive motor status signals (avoids newing StatusSignal each time)
    BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveMotorVoltage, driveSupplyCurrent, driveTemp);
  
    // Update cached state (avoids newing SwerveModuleState each time)
    cachedState.speedMetersPerSecond = Conversions.rotationsToMeters(
      driveVelocity.getValueAsDouble(), 
      DriveConstants.kDriveGearRatio, 
      DriveConstants.kWheelCircumference
    );
    cachedState.angle = currentAngle;

    // The position sample is a few ms old by the time we read it, 
    // so project it forward to "now" using the velocity signal.
    double compensatedRotations = BaseStatusSignal
      .getLatencyCompensatedValue(drivePosition, driveVelocity)
      .in(Rotations);

    // Update cached position (avoids newing SwerveModuleState each time)
    cachedPosition.distanceMeters = Conversions.rotationsToMeters(
      compensatedRotations,
      DriveConstants.kDriveGearRatio,
      DriveConstants.kWheelCircumference
    );
    cachedPosition.angle = currentAngle;

    // Update the absolute encoder (for diagnostics)
    absoluteEncoder.periodic();

    // Check for encoder drift and reset if necessary
    checkEncoderDrift();
  }

  /**
   * SIMULATION ONLY: Advances this module's physics by one loop.
   * Called by the drive subsystem's simulationPeriodic() method.
   * @param dtSeconds Time step in seconds
   */
  public void simulationPeriodic(double dtSeconds) {
    // Only initialize simulation if running in simulation mode
    if (!RobotBase.isSimulation()) {
      return;
    }

    double batteryVolts = RobotController.getBatteryVoltage();

    // ---- Drive wheel ----
    // 1. Tell the simulated TalonFX what the battery is doing
    driveMotorSim.setSupplyVoltage(batteryVolts);

    // 2. Feed the voltage the real velocity controller chose into the physics
    driveWheelSim.setInputVoltage(driveMotorSim.getMotorVoltage());
    driveWheelSim.update(dtSeconds);

    // 3. Write the physics result back as rotor position & velocity (motor rotations)
    driveMotorSim.setRawRotorPosition(Conversions.radiansToRotations(
      driveWheelSim.getAngularPositionRad(), 
      DriveConstants.kDriveGearRatio
    ));
    driveMotorSim.setRotorVelocity(Conversions.radiansToRotations(
      driveWheelSim.getAngularVelocityRadPerSec(), 
      DriveConstants.kDriveGearRatio
    ));

    // ---- Steering ----
    // 1. Feed the voltage the SparkMax's closed-loop controller chose into the physics
    steerAssemblySim.setInputVoltage(steerMotorSim.getAppliedOutput() * batteryVolts);
    steerAssemblySim.update(dtSeconds);

    // 2. Write the physics result back as encoder position & velocity. The SparkMax 
    //    reports velocity in motor RPM, so multiply the output shaft speed by the gear ratio.
    double steerMotorRPM = Units.radiansPerSecondToRotationsPerMinute(
      steerAssemblySim.getAngularVelocityRadPerSec() * DriveConstants.kSteerGearRatio
    );
    steerMotorSim.iterate(steerMotorRPM, batteryVolts, dtSeconds);

    // 3. iterate() integrates its own position, so re-sync it with the physics model.
    //    This stops the relative encoder and absolute encoder from slowly disagreeing, 
    //    which would otherwise trigger checkEncoderDrift().
    steerMotorSim.setPosition(Conversions.radiansToRotations(
      steerAssemblySim.getAngularPositionRad(), 
      DriveConstants.kSteerGearRatio
    ));

    // 4. The absolute encoder always reports the true angle of the module
    absoluteEncoder.setSimulatedAngleRadians(steerAssemblySim.getAngularPositionRad());
  }

  /**
   * Creates the physics models for this module and points them at the simulated
   * motor controllers. The real TalonFX / SparkMax control code keeps running 
   * unchanged. The physics models just play the part of the motor, gearbox and wheel.
   */
  private void initSimulation() {
    // Only initialize simulation if running in simulation mode
    if (!RobotBase.isSimulation()) {
      return;
    }

    // --- Drive: Kraken X60 -> gearbox -> wheel (with 1/4 of the robot's mass reflected to it)
    DCMotor kraken = DCMotor.getKrakenX60(1);
    driveWheelSim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(kraken, DriveConstants.kSimDriveMOI, DriveConstants.kDriveGearRatio),
      kraken
    );
    driveMotorSim = driveMotor.getSimState();

    // Match this to the InvertedValue in getDriveMotorConfig(). Phoenix applies the 
    // configured inversion itself; this only describes how the motor is mounted.
    driveMotorSim.Orientation = ChassisReference.CounterClockwise_Positive;

    // --- Steer: NEO -> gearbox -> module casing
    DCMotor neo = DCMotor.getNEO(1);
    steerAssemblySim = new DCMotorSim(
      LinearSystemId.createDCMotorSystem(neo, DriveConstants.kSimSteerMOI, DriveConstants.kSteerGearRatio),
      neo
    );
    steerMotorSim = new SparkMaxSim(steerMotor, neo);

    // Start with the wheel pointing straight ahead and every sensor agreeing about it
    driveWheelSim.setState(0.0, 0.0);
    steerAssemblySim.setState(0.0, 0.0);
    absoluteEncoder.setSimulatedAngleRadians(0.0);
    steerMotorSim.setPosition(0.0);
    resetEncoders();
  }

  /**
   * SIMULATION ONLY: Gets this module's state straight from the physics models,
   * bypassing the cached state that periodic() refreshed before this loop's physics ran.
   */
  public SwerveModuleState getSimulatedState() {
    return new SwerveModuleState(
      driveWheelSim.getAngularVelocityRadPerSec() * DriveConstants.kWheelRadiusMeters,
      Rotation2d.fromRadians(steerAssemblySim.getAngularPositionRad())
    );
  }

  /**
   * Resets the steer encoder to the absolute encoder if they disagree for 0.2 s.
   * Small errors are only trusted when the module is stationary. Large errors are 
   * fixed even while driving, since a wheel that far off is worse than a brief correction.
   */
  private void checkEncoderDrift() {
    // Get the absolute encoder voltage (for diagnostics)
    double volts = absoluteEncoder.getRawVoltage();

    // Check if the absolute encoder voltage is within a valid range
    boolean voltsOk = volts > 0.15 && volts < 4.85;

    // Check the difference between the absolute encoder and the relative encoder
    double errorRad = Math.abs(Utils.normalizeAngleRadians(
      absoluteEncoder.getAngleRadians() - getSteerAngleRadians()
    ));

    // Check if the module is stationary
    boolean stationary = Math.abs(cachedState.speedMetersPerSecond) < 0.05 
      && Math.abs(getSteerVelocityRadPerSec()) < 0.5;

    // Check if the error is large enough to reset the encoder.
    boolean gross = errorRad > DriveConstants.kDriftGrossRad;

    // Fine errors are only reset when stationary
    boolean fine = stationary && errorRad > DriveConstants.kDriftFineRad;

    // Count consecutive bad loops, reset on any good one
    driftLoops = (voltsOk && (gross || fine)) ? driftLoops + 1 : 0;

    // If the error has persisted for enough loops, reset the steer encoder to the absolute encoder
    if (driftLoops >= DriveConstants.kDriftDebounceLoops) {
      resetSteerEncoder();
      resyncCount++;
      driftLoops = 0;
    }
  }

  /**
   * Resets the drive and steering encoders.
   */
  public void resetEncoders() {
    driveMotor.setPosition(0);
    resetSteerEncoder();
  }

  /**
   * Resets the steer encoder.
   * Steer encoder is synchronized to the absolute encoder.
   */
  public void resetSteerEncoder() {
    steerEncoder.setPosition(Conversions.radiansToRotations(
      absoluteEncoder.getAngleRadians(), 
      DriveConstants.kSteerGearRatio
    ));
  }

  /**
   * Gets the name of the swerve module
   * @return The module name
   */
  public String getName() {
    return moduleName;
  }

  /** 
   * For the shared drive tuner. 
   */
  public TalonFX getDriveMotor() {
    return driveMotor;
  }

  /** 
   * For the shared steer tuner.
   */
  public SparkMax getSteerMotor() {
    return steerMotor;
  }

  /**
   * Gets the target state of the swerve module
   * @return
   */
  public SwerveModuleState getTargetState() {
    return new SwerveModuleState(targetState.speedMetersPerSecond, targetState.angle);
  }

  /**
   * Gets the most recent cached state of the swerve module
   * Updated in periodic() to help with optimization
   * @return Defensive copy of cached SwerveModuleState
   */
  public SwerveModuleState getState() {
    return new SwerveModuleState(cachedState.speedMetersPerSecond, cachedState.angle);
  }

  /**
   * Gets the most recent cached position of the swerve module
   * Updated in periodic() to help with optimization
   * @return Defensive copy of cached SwerveModulePosition
   */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(cachedPosition.distanceMeters, cachedPosition.angle);
  }

  /**
   * Sets the desired state of the swerve module
   * @param desiredState The desired SwerveModuleState
   * @param feedforward The feedforward force to apply
   */
  public void setDesiredState(SwerveModuleState desiredState, Force feedforward) {
    setDesiredState(desiredState, feedforward, true);
  }

  /**
   * Sets the desired state of the swerve module
   * @param desiredState The desired SwerveModuleState
   * @param feedforward The feedforward force to apply
   * @param updateSteer Whether to update the steering angle or leave it alone (anti-jitter)
   */
  public void setDesiredState(SwerveModuleState desiredState, Force feedforward, boolean updateSteer) {
    // Bad input: stop driving, leave the steer setpoint alone
    if (
      desiredState == null ||
      desiredState.angle == null ||
      !Double.isFinite(desiredState.speedMetersPerSecond) ||
      !Double.isFinite(desiredState.angle.getRadians())
    ) {
      setDriveVelocity(0.0, null);
      return;
    }

    // Command the robot to move
    setDriveVelocity(desiredState.speedMetersPerSecond, feedforward);
    
    // Anti-jitter: when updateSteer is false, the steer motor keeps its last setpoint
    if (updateSteer) {
      setSteerAngle(desiredState.angle.getRadians());
    }
  }

  /**
   * Sets the drive motor velocity adjusted for gear ratio and wheel circumference
   * @param velocityMPS Desired velocity in m/s
   * @param feedforward The feedforward force to apply
   */
  private void setDriveVelocity(double velocityMPS, Force feedforward) {
    // Clamp the velocity to a safe range
    double clamped = MathUtil.clamp(
      velocityMPS, 
      -DriveConstants.kMaxSpeedMetersPerSecond, 
      DriveConstants.kMaxSpeedMetersPerSecond
    );

    // Update the target state for telemetry
    targetState.speedMetersPerSecond = clamped;

    // Convert velocity (m/s) to motor rotations per second (RPS)
    double velocityRPS = Conversions.metersToRotations(
      clamped, 
      DriveConstants.kDriveGearRatio, 
      DriveConstants.kWheelCircumference
    );

    // Convert force (N) to voltage
    double feedforwardVolts = 0.0;
    if (feedforward != null) {
      double volts = feedforward.in(Newtons) * DriveConstants.kDriveVoltsPerNewton;
      if (Double.isFinite(volts)) {
        feedforwardVolts = MathUtil.clamp(volts, -12.0, 12.0);
      }
    }

    // Command the drive motor with velocity and feedforward
    driveMotor.setControl(driveVelocityRequest.withVelocity(velocityRPS).withFeedForward(feedforwardVolts));
  }

  /**
   * Sets the steering angle in radians, normalized to the range (-π, π)
   * Public for sysId or testing, but should normally be called by setDesiredState()
   * @param angleRadians Desired angle in radians
   */
  public void setSteerAngle(double angleRadians) {
    // Ignore bad input
    if (!Double.isFinite(angleRadians)) {
      return;
    }

    // Normalize the angle to (-π, π) for safety and consistency
    double wrapped = Utils.normalizeAngleRadians(angleRadians);
    
    // Update the target state for telemetry
    targetState.angle = Rotation2d.fromRadians(wrapped);

    // Convert the angle to motor rotations
    double rotations = Conversions.radiansToRotations(wrapped, DriveConstants.kSteerGearRatio);

    // Command the steering motor to the desired angle
    steerPIDController.setSetpoint(rotations, SparkMax.ControlType.kPosition);
  }

  /**
   * Set both drive and steering motor motor to brake/coast mode
   * @param brake True for brake mode, false for coast mode
   */
  public void setMotorBrake(boolean brake) {
    // Set drive motor neutral/idle mode
    driveMotor.setNeutralMode(brake ? NeutralModeValue.Brake : NeutralModeValue.Coast);
    
    // Set steering motor neutral/idle mode
    SparkMaxConfig brakeConfig = new SparkMaxConfig();
    brakeConfig.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);

    // Apply the configuration to the steering motor
    SparkMaxFactory.patchConfig(steerMotor, brakeConfig);
  }

  /**
   * Stops both drive and steering motors
   */
  public void stop() {
    driveMotor.stopMotor();
    steerMotor.stopMotor();
  }

  // ---------------------------------------------------------------------------------------
  // Control methods used by SysId or testing (not used by main drive code)
  // ---------------------------------------------------------------------------------------

  /**
   * Gets the current drive position in meters
   * @return The drive position in meters
   */
  public double getDrivePositionMeters() { 
    return cachedPosition.distanceMeters; 
  }

  /**
   * Gets the current drive velocity in meters per second
   * @return The drive velocity in meters per second
   */
  public double getDriveVelocityMPS() { 
    return cachedState.speedMetersPerSecond; 
  }

  /**
   * Gets the current drive voltage in volts
   * @return The drive voltage in volts
   */
  public double getDriveVoltage() { 
    return driveMotorVoltage.refresh().getValueAsDouble(); 
  }

  /**
   * Sets the drive motor voltage directly (for sysId or testing)
   * @param volts Desired voltage in volts
   */
  public void setDriveVoltage(double volts) {
    driveMotor.setControl(driveVoltageRequest.withOutput(volts));
  }

  /**
   * Gets the current steering angle from the relative encoder in radians (normalized to (-π, π))
   * @return The steering angle in radians
   */
  public double getSteerAngleRadians() {
    return Utils.normalizeAngleRadians(getSteerPositionRadians());
  }

  /**
   * Gets the current steering position from the relative encoder in radians (unwrapped)
   * @return The steering position in radians
   */
  public double getSteerPositionRadians() {
    return Conversions.rotationsToRadians(steerEncoder.getPosition(), DriveConstants.kSteerGearRatio);
  }

  /**
   * Gets the current steering velocity in radians per second
   * @return The steering velocity in radians per second
   */
  public double getSteerVelocityRadPerSec() {
    return Conversions.rotationsToRadians(steerEncoder.getVelocity() / 60.0, DriveConstants.kSteerGearRatio);
  }

  /**
   * Gets the current steering voltage in volts
   * @return The steering voltage in volts
   */
  public double getSteerVoltage() {
    return steerMotor.getAppliedOutput() * steerMotor.getBusVoltage();
  }

  /**
   * Sets the steering motor voltage directly (for sysId or testing)
   * @param volts Desired voltage in volts
   */
  public void setSteerVoltage(double volts) {
    steerMotor.setVoltage(volts);
  }
  
  /**
   * Initialize the data sent to SmartDashboard
   */
  @Override
  public void initSendable(SendableBuilder builder) {
    builder.addDoubleProperty("Target Speed (mps)", () -> Utils.showDouble(targetState.speedMetersPerSecond), null);
    builder.addDoubleProperty("Target Angle (deg)", () -> Utils.showDouble(targetState.angle.getDegrees()), null);
    builder.addDoubleProperty("Current Speed (mps)", () -> Utils.showDouble(cachedState.speedMetersPerSecond), null);
    builder.addDoubleProperty("Current Angle (deg)", () -> Utils.showDouble(cachedState.angle.getDegrees()), null);
    builder.addDoubleProperty("Drive Voltage (V)", () -> Utils.showDouble(driveMotorVoltage.getValueAsDouble()), null);
    builder.addDoubleProperty("Drive Current (A)", () -> Utils.showDouble(driveSupplyCurrent.getValueAsDouble()), null);
    builder.addDoubleProperty("Drive Temp (deg C)", () -> Utils.showDouble(driveTemp.getValueAsDouble()), null);
    builder.addDoubleProperty("Steer Voltage (V)", () -> Utils.showDouble(getSteerVoltage()), null);
    builder.addDoubleProperty("Steer Current (A)", () -> Utils.showDouble(steerMotor.getOutputCurrent()), null);
    builder.addDoubleProperty("Steer Temp (deg C)", () -> Utils.showDouble(steerMotor.getMotorTemperature()), null);
    builder.addIntegerProperty("Steer Resync Count", () -> resyncCount, null);
  }
}
