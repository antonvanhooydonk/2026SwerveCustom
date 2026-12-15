// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

import frc.robot.Constants.FieldConstants;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class DriveConstants {
  // ------------------------------------------------------------
  // Maximum drive & turning speeds - adjust as necessary
  // ------------------------------------------------------------
  public static final double kMaxSpeedMetersPerSecond = Units.feetToMeters(14); // max translational speed, ensure <= kMaxDriveVelocityAt12VoltsMPS (15.5), set 7 in loft, 10 - 14 at competition
  public static final double kMaxAccelMetersPerSecondSq = Units.feetToMeters(48); // was 16, max translational acceleration
  public static final double kMaxDecelMetersPerSecondSq = Units.feetToMeters(48); // was 32, max translational deceleration
  public static final double kMaxAngularSpeedRadsPerSecond = Units.rotationsToRadians(1.6); // max rotational speed. Physical ceiling = kMaxSpeedMetersPerSecond / 0.413 m (module radius) = ~1.64 rot/s, so keep <= that
  public static final double kSlowModeMaxSpeedMetersPerSecond = Units.feetToMeters(5.0); // max translational speed in slow mode, set 3.5 in loft, 5 - 7 at competition
  public static final double kSlowModeMaxAngularSpeedRadsPerSecond = Units.rotationsToRadians(0.4); // max rotational speed in slow mode
  public static final double kSteerAntiJitterSpeedFraction = 0.01; // skip steer updates below 1% of max speed

  public static final boolean kUseSetpointGenerator = false;

  // ------------------------------------------------------------
  // Driver joystick settings
  // ------------------------------------------------------------
  public static final double kRotationSlewRateLimit = 7.0; // was 4, limit for rotational acceleration
  public static final double kJoystickInputExponent = 1.0; // 1 = linear, 2 = square, 3 = cube
  public static final double kJoystickDeadband      = 0.1; // typically 0.05 to 0.15

  // ------------------------------------------------------------
  // Alignment tolerances for auto start pose
  // ------------------------------------------------------------
  public static final Pose2d kBlueSeedPose = new Pose2d(2.0, FieldConstants.kFieldWidthMeters / 2.0, Rotation2d.kZero);
  public static final Pose2d kRedSeedPose = FlippingUtil.flipFieldPose(kBlueSeedPose);
  public static final double kStartPoseTranslationToleranceMeters = Units.inchesToMeters(2.0);
  public static final double kStartPoseRotationToleranceDegrees = 2.0;
  public static final double kStartPoseMaxVisionAgeSeconds = 3.0;

  // ------------------------------------------------------------
  // Drift detection constants
  // ------------------------------------------------------------
  public static final double kDriftFineRad = Units.degreesToRadians(10.0);  // small drift: only trusted when stationary
  public static final double kDriftGrossRad = Units.degreesToRadians(45.0); // above any timing skew: fixed even while driving
  public static final int kDriftDebounceLoops = 10;                         // 0.2 s at 20 ms loops

  // ------------------------------------------------------------
  // Vision fusion measurement settings
  // ------------------------------------------------------------  
  /** Maximum age of vision measurements to accept (seconds) */
  public static final double kVisionMeasurementMaxAge = 0.3;
  
  /** Maximum allowed translation jump for added vision measurements (meters) */
  public static final double kVisionMaxTranslationJumpMeters = 1.0;

  /** A "jump" must persist this long, at a consistent location, before we believe it. */
  public static final double kVisionJumpOverrideSeconds = 1.0;

  /** Rejected jumps within this distance of each other count as the same streak. */
  public static final double kVisionJumpConsistencyMeters = 0.5;

  // Reject vision while the robot is moving too fast for a clean camera frame (motion blur).
  public static final double kVisionMaxAngularVelocityRadPerSec = 2.0;   // ~115 deg/s
  public static final double kVisionMaxLinearVelocityMetersPerSec = 4.0; // set very high to effectively disable

  // ============================================================
  // BELOW THIS LINE SHOULDN'T BE CHANGED AT COMPETITION
  // ============================================================

  // ------------------------------------------------------------
  // Physical constants - adjust these to robot each year
  // ------------------------------------------------------------
  public static final double kTrackWidthMeters = Units.inchesToMeters(23); // distance between left and right wheels
  public static final double kTrackLengthMeters = Units.inchesToMeters(23); // distance between front and back wheels
  public static final double kWheelDiameterMeters = Units.inchesToMeters(4.0);
  public static final double kWheelRadiusMeters = kWheelDiameterMeters / 2.0;
  public static final double kWheelCircumference = kWheelDiameterMeters * Math.PI;
  public static final double kDriveGearRatio = 6.75; // Drive gear ratio for MK4i L2
  public static final double kSteerGearRatio = 21.4285714286; // Steering gear ratio
  public static final double kWheelCOF = 1.19; // could try 1.0 to 1.3, coefficient of friction of wheel on carpet
  public static final double kRobotMassKg = Units.lbsToKilograms(134);
  public static final double kRobotMOI = (1.0 / 12.0) * kRobotMassKg * ((kTrackWidthMeters * kTrackWidthMeters) + (kTrackLengthMeters * kTrackLengthMeters)); // kg m^2, moment of inertia about center of robot
  public static final double kMaxDriveVelocityAt12VoltsMPS = Units.feetToMeters(15.5); // MK4i L2 Kraken non-FOC With 14t pinion (https://www.swervedrivespecialties.com/products/mk4i-swerve-module?variant=47316033798445)
  public static final double kSteerMaxAngularSpeedRadsPerSecond = Units.rotationsToRadians(3.0); // steering motor max rotational speed (not the same as robot rotational speed)
  public static final double kDriveMotorKT = 0.0194; // Torque constant of the drive motor (Nm/A)
  public static final double kDriveMotorOhms = 0.033; // Resistance of the drive motor (Ohms)
  public static final double kDriveVoltsPerNewton = kWheelRadiusMeters / kDriveGearRatio / kDriveMotorKT * kDriveMotorOhms;
  public static final double kGyroAngleOffsetDegrees = 0.0; // default 0.0 - Rotate the gyro X axis if the gyro was not installed facing forward
  public static final double kPeriodicTimeSeconds = 0.02; // 20ms (default)
  public static final double kSkewLookaheadSeconds = 0.1; // lookahead for skew compensation, YAGSL used 0.1
 
  // Simulation constants
  public static final double kSimDriveMOI = (kRobotMassKg / 4.0) * kWheelRadiusMeters * kWheelRadiusMeters; // kg m^2, simulation only: 1/4 of the robot's mass reflected to each wheel
  public static final double kSimSteerMOI = 0.004; // kg m^2, simulation only: rotating inertia of the steer assembly (module casing + wheel)

  // Define the module translations from the robot's center
  // See: https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html#coordinate-system
  public static final Translation2d[] kSwerveModuleTranslations = new Translation2d[] {
    new Translation2d( kTrackLengthMeters / 2,  kTrackWidthMeters / 2), // FL
    new Translation2d( kTrackLengthMeters / 2, -kTrackWidthMeters / 2), // FR
    new Translation2d(-kTrackLengthMeters / 2,  kTrackWidthMeters / 2), // BL
    new Translation2d(-kTrackLengthMeters / 2, -kTrackWidthMeters / 2)  // BR
  };

  // ------------------------------------------------------------
  // Swerve module constants
  // ------------------------------------------------------------
  public static final boolean kFrontLeftDriveInverted = false;
  public static final boolean kFrontLeftSteerInverted = true;
  public static final boolean kFrontLeftAbsEncoderInverted = false;
  public static final double kFrontLeftAbsEncoderOffsetRadians = Units.degreesToRadians(18.8);

  public static final boolean kFrontRightDriveInverted = false;
  public static final boolean kFrontRightSteerInverted = true;
  public static final boolean kFrontRightAbsEncoderInverted = false;
  public static final double kFrontRightAbsEncoderOffsetRadians = Units.degreesToRadians(117.0);
  
  public static final boolean kBackLeftDriveInverted = false;
  public static final boolean kBackLeftSteerInverted = true;
  public static final boolean kBackLeftAbsEncoderInverted = false;
  public static final double kBackLeftAbsEncoderOffsetRadians = Units.degreesToRadians(158.4);

  public static final boolean kBackRightDriveInverted = false;
  public static final boolean kBackRightSteerInverted = true;
  public static final boolean kBackRightAbsEncoderInverted = false;
  public static final double kBackRightAbsEncoderOffsetRadians = Units.degreesToRadians(294.0);

  // ------------------------------------------------------------
  // Autobuilder constants
  // ------------------------------------------------------------
  public static final double kStagingDistanceMeters = 0.75;
  public static final double kStagingEndVelocityMPS = 0.03;
  public static final double kAlignTranslationToleranceMeters = 0.05;
  public static final double kAlignRotationToleranceRadians = Units.degreesToRadians(3.0);
  public static final double kAlignTimeoutSeconds = 8.0;

  // Fast open field travel when approaching 
  public static final PathConstraints kStagingConstraints = new PathConstraints(
    3.5,
    3.0,
    Units.degreesToRadians(540),
    Units.degreesToRadians(720)
  );
  
  // Slow creeping control for the final alignment
  public static final PathConstraints kPrecisionConstraints = new PathConstraints(
    1.0, 
    1.5,
    Units.degreesToRadians(180), 
    Units.degreesToRadians(360)
  );

  // Robot configuration for PathPlanner, AutoBuilder and setpoint generator
  public static final RobotConfig kRobotConfig = new RobotConfig(
    kRobotMassKg,
    kRobotMOI,
    new ModuleConfig(
      kWheelRadiusMeters,
      kMaxSpeedMetersPerSecond, // must match the clamp in DriveModule.setDriveVelocity()
      kWheelCOF, 
      DCMotor.getKrakenX60(1).withReduction(kDriveGearRatio),
      60.0, // match withStatorCurrentLimit(nn) in module drive motor config
      1
    ),
    kSwerveModuleTranslations
  );
 
  /**
   * ------------------------------------------------------------
   * Tuning order
   * ------------------------------------------------------------   * 
   * 1. Drive kS/kV: run your existing drive SysId routine in test mode. 
   *    Your current kV = 0.12 is a free-speed estimate and is probably 
   *    close, but let SysId confirm it.
   * 2. Drive kP: with kV right, command a step (for example 2 m/s straight) 
   *    and raise kP until tracking is crisp without chatter. A small kP is 
   *    typical once kV is accurate.
   * 3. Steer kP/kD: with the robot on blocks, command 90° steps and watch the angle error.
   *    Raise kP until the module snaps there, then add a little kD if it overshoots. 
   *    Leave the steer kS/kV/kA at 0 for position control
   */

  // ------------------------------------------------------------
  // Drive PID constants (tune these each year for the robot)
  // ------------------------------------------------------------
  // Tuning Process:
  // 1. Characterize with SysId tool
  // 2. Start with feedforward only (kP = 0)
  // 3. Add minimal P gain if needed (usually 0.05 - 0.2)
  // 4. Avoid I and D unless absolutely necessary
  // Setting	Value	    Why
  // kDriveKP	0.02	    Much softer than your current 0.1, but still holds speed under load
  // kDriveKV	0.12–0.13	Match your measured value; YAGSL's was about 0.133
  // kDriveKS	0.0–0.06	YAGSL used 0; keep a small value if low-speed motion is sticky
  public static final double kDriveKP = 0.03;   // usually 0.01 - 0.2, could try 0.03
  public static final double kDriveKI = 0.0;
  public static final double kDriveKD = 0.0;
  public static final double kDriveKS = 0.06;   // Static friction usually 0.05 to 0.10
  public static final double kDriveKV = 0.12;   // Velocity feedforward, usually 0.11 to 0.13
  public static final double kDriveKA = 0.0;    // Acceleration feedforward, usually 0.0 to 0.15, adjust in 0.05 increments
  public static final double kDriveClosedLoopRampSeconds = 0.25; // seconds, 0 V to 12 V, YAGSL was 0.25, could start with 0.1 instead

  // ------------------------------------------------------------
  // Steering PID constants (tune these each year for the robot)
  // ------------------------------------------------------------
  // Tuning Process:
  // 1. Start with P only (I=0, D=0)
  // 2. Increase P until fast response without overshoot
  // 3. Add small D if oscillating (typically 0.01 - 0.1)
  // 4. Avoid I unless steady-state error (very rare in steering)
  public static final double kSteerKP = 0.17;   // usually 0.25 - 0.4 was 0.25
  public static final double kSteerKI = 0.0;    // usually 0.0
  public static final double kSteerKD = 0.0;    // usually 0.0 - 0.10
  public static final double kSteerKS = 0.0;    // usually 0.0 - 0.10, Rev recommends 0 
  public static final double kSteerKV = 0.0;    // usually 0.0 - 0.10, Rev recommends 0 
  public static final double kSteerKA = 0.0;    // usually 0.0 - 0.10, Rev recommends 0 
  public static final double kSteerClosedLoopRampSeconds = 0.25; // seconds, 0 to full output, YAGSL was 0.25, could start with 0.1 instead
}
