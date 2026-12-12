// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import com.studica.frc.AHRS.NavXUpdateRate;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.shared.Utils;

/**
 * Wrapper class for the navX2 gyro (MXP SPI) that is used by the robot's swerve drive.
 */
public class Navx2Gyro implements Sendable {
  // Hardware components
  private final AHRS gyro;

  private static final double kCalibrationTimeoutSeconds = 20.0;

  private double calibrationStartSeconds = Timer.getFPGATimestamp();
  private boolean wasCalibrating = false;
  private boolean calibrationReported = false;
  private boolean calibrationTimedOut = false;

  private final Alert disconnectedAlert = new Alert("NavX gyro disconnected! Heading is unreliable.", AlertType.kError);
  private final Alert calibrationAlert = new Alert("NavX calibration timed out at boot. Heading may be bad.", AlertType.kError);

  // Simulated heading (CCW positive). Only used when running in simulation, since the
  // real AHRS has no physical robot to measure there.
  private Rotation2d simAngle = Rotation2d.kZero;

  // A loss only counts once it has lasted this long, so a single dropped SPI frame is ignored
  private final Debouncer disconnectDebouncer = new Debouncer(0.25, DebounceType.kRising);

  // Gyro must be connected and calibrated this long before field-relative driving is trusted again
  private static final double kStableSeconds = 1.0;
  private final Debouncer stableDebouncer = new Debouncer(kStableSeconds, DebounceType.kRising);

  // Cached once per loop in periodic() so every consumer sees the same debounced values
  private boolean ready = false;
  private boolean stable = false;

  // Diagnostics: counts raw isConnected() drops (before debouncing)
  private boolean lastConnected = true;
  private int dropCount = 0;

  /**
   * Creates a new Navx2Gyro object.
   */
  public Navx2Gyro() {
    // Create the gyro
    gyro = new AHRS(NavXComType.kMXP_SPI, NavXUpdateRate.k100Hz);

    // Set the gyro angle adjustment to match the physical mounting of the gyro on the robot
    gyro.setAngleAdjustment(DriveConstants.kGyroAngleOffsetDegrees);

    // Initialize dashboard values
    SmartDashboard.putData("Drive/Gyro", this);
  }

  /**
   * Periodic method to be called by drive subsystem's periodic.
   * Must run before anything reads isReady() or isStable() in the same loop.
   */
  public void periodic() {
    // The simulated gyro is always connected and calibrated
    if (RobotBase.isSimulation()) {
      return;
    }

    boolean connected = gyro.isConnected();
    boolean calibrating = gyro.isCalibrating();

    // Log every raw drop once (console only, no dashboard toast) with the context
    // needed to tell a power dip from a loose connection
    if (!connected && lastConnected) {
      dropCount++;
      DriverStation.reportWarning(String.format(
        "NavX isConnected()=false (event #%d, calibrating=%b, battery=%.2fV)",
        dropCount, calibrating, RobotController.getBatteryVoltage()), false);
    }
    lastConnected = connected;

    // A loss only counts once it has lasted the debounce time
    boolean disconnected = disconnectDebouncer.calculate(!connected);

    // Ready = confirmed connected and not calibrating. Used for odometry and the alert,
    // so short blips no longer flip heading to wheel integration
    ready = !disconnected && !calibrating;

    // Stable drops with ready, and returns only after kStableSeconds of continuous good data
    stable = stableDebouncer.calculate(ready);

    // A new calibration run (first boot, or a NavX reboot mid-match) restarts the clock
    // and clears the report flag so the result gets reported again
    if (calibrating && !wasCalibrating) {
      calibrationStartSeconds = Timer.getFPGATimestamp();
      calibrationReported = false;
    }
    wasCalibrating = calibrating;

    // Report calibration result once, whenever it actually finishes
    if (connected && !calibrating && !calibrationReported) {
      calibrationReported = true;
      calibrationTimedOut = false;
      Utils.logInfo("Gyro calibration completed successfully.");
    }

    // Flag (once) if calibration is taking too long, but keep waiting
    if (
      calibrating &&
      !calibrationTimedOut &&
      Timer.getFPGATimestamp() - calibrationStartSeconds > kCalibrationTimeoutSeconds
    ) {
      calibrationTimedOut = true;
      Utils.logError("Gyro calibration timed out!");
    }

    disconnectedAlert.set(disconnected);
    calibrationAlert.set(calibrationTimedOut && calibrating);
  }

  /**
   * True while the NavX is still calibrating.
   */
  public boolean isCalibrating() {
    if (RobotBase.isSimulation()) {
      return false;
    }
    return gyro.isCalibrating();
  }

  /**
   * True when the gyro is confirmed connected (loss debounced) and finished calibrating,
   * so its angle can be trusted for odometry.
   */
  public boolean isReady() {
    return RobotBase.isSimulation() || ready;
  }

  /**
   * True when the gyro has been ready continuously for kStableSeconds.
   * Goes false as soon as isReady() does, and returns after kStableSeconds of
   * continuous good data. Use this to decide whether to trust the heading for
   * field-relative driving, and isReady() for the odometry angle itself.
   */
  public boolean isStable() {
    return RobotBase.isSimulation() || stable;
  }

  /**
   * Gets the current gyro angle. This may not match the robot's heading
   * due to initial offset, or drift over time. Generally, this is only
   * used as input into the swerve drive PoseEstimator, and then our
   * robot can be driven based on the PoseEstimator's heading.
   * @return The current gyro angle as a Rotation2d, CCW positive
   */
  public Rotation2d getAngle() {
    if (RobotBase.isSimulation()) {
      return simAngle;
    }
    return gyro.getRotation2d();
  }

  /**
   * Gets the current roll of the robot
   * @return Current roll in degrees
   */
  public double getRoll() {
    return gyro.getRoll();
  }

  /**
   * Gets the current pitch of the robot (for auto-balancing)
   * @return Current pitch in degrees
   */
  public double getPitch() {
    return gyro.getPitch();
  }

  /**
   * Gets the current yaw of the robot, CCW positive like getAngle().
   * Unlike getAngle(), this does not include the angle adjustment
   * or accumulate past +/-180 degrees.
   * @return Current yaw in degrees -180 to 180, CCW positive
   */
  public double getYaw() {
    if (RobotBase.isSimulation()) {
      return simAngle.getDegrees();
    }
    return -gyro.getYaw();
  }

  /**
   * SIMULATION ONLY: Integrates the robot's true angular velocity into the simulated heading.
   * Call once per loop from the drive subsystem's simulationPeriodic().
   * @param omegaRadPerSec Robot angular velocity, CCW positive
   * @param dtSeconds Time step in seconds
   */
  public void simulate(double omegaRadPerSec, double dtSeconds) {
    simAngle = simAngle.plus(Rotation2d.fromRadians(omegaRadPerSec * dtSeconds));
  }

  /**
   * Initialize the data sent to SmartDashboard
   */
  @Override
  public void initSendable(SendableBuilder builder) {
    builder.setSmartDashboardType("Gyro");
    builder.addDoubleProperty("Value", () -> getAngle().getDegrees(), null);
    builder.addDoubleProperty("Roll (degs)", this::getRoll, null);
    builder.addDoubleProperty("Pitch (degs)", this::getPitch, null);
    builder.addDoubleProperty("Yaw (degs)", this::getYaw, null);
    builder.addBooleanProperty("Ready", this::isReady, null);
    builder.addIntegerProperty("Drop events", () -> dropCount, null);
  }
}
