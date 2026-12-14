// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Newtons;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.util.Arrays;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.TalonFX;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Force;
import edu.wpi.first.units.measure.MutDistance;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.units.measure.MutVoltage;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.Constants.AnalogConstants;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.TuningConstants;
import frc.robot.shared.SlewRateLimiter2d;
import frc.robot.shared.SparkMaxTuner;
import frc.robot.shared.TalonFXTuner;
import frc.robot.shared.Utils;

/**
 * Swerve drive subsystem.
 * 
 * Integrated functionality:
 * 1. PathPlanner 
 * 2. PhotonVision integration via VisionSubsystem
 * 3. Slew rate limiting for smoother joystick control
 */
public class DriveSubsystem extends SubsystemBase {
  // Gyroscope
  private final Navx2Gyro gyro;

  // Swerve modules - ensure indexed order is 0 = FL, 1 = FR, 2 = BL, 3 = BR
  private final DriveModule[] modules;

  // Kinematics and odometry
  private final SwerveDriveKinematics kinematics;
  private final SwerveDrivePoseEstimator poseEstimator;

  // Setpoint generator
  private final SwerveSetpointGenerator setpointGenerator;
  private SwerveSetpoint driveSetpoint;

  // Field visualization
  private final Field2d field2d = new Field2d();

  // Simulation only: wheel-only odometry that ignores vision. In simulation the wheels roll
  // perfectly without slip, so this is the robot's "true" pose. Compare it against the pose 
  // estimator to see how much vision corrections are moving you, or feed it to a vision sim.
  private SwerveDriveOdometry simTruthOdometry;
  private final SwerveModuleState[] simStates = new SwerveModuleState[4];

  // Cached zero feedforward for when the input speeds are invalid or feedforwards are unusable
  private static final DriveFeedforwards kZeroFeedforwards = DriveFeedforwards.zeros(4);

  // Slew rate limiters for joystick translation and rotation
  private final SlewRateLimiter2d translationLimiter = new SlewRateLimiter2d(
    DriveConstants.kMaxAccelMetersPerSecondSq,
    DriveConstants.kMaxDecelMetersPerSecondSq
  );
  private final SlewRateLimiter rLimiter = new SlewRateLimiter(
    DriveConstants.kRotationSlewRateLimit * DriveConstants.kMaxAngularSpeedRadsPerSecond
  );

  // Current robot state
  private boolean fieldRelative = true;
  private boolean slowMode = false;
  private boolean brakeMode = true;
  private double lastAcceptedVisionSeconds = Double.NaN;
  private long acceptedVisionCount = 0;
  private long rejectedVisionCount = 0;
  private long blurRejectedVisionCount = 0;
  private double jumpStreakStartSeconds = Double.NaN;
  private Translation2d lastRejectedJump = null;
  private ChassisSpeeds robotRelativeSpeeds = new ChassisSpeeds();
  private ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds();
  private Rotation2d odometryAngle;
  private boolean gyroWasReady;
  private SwerveModulePosition[] lastPositions;

  // Alliance that the pose heading was last seeded for (empty = not seeded yet)
  private Optional<Alliance> seededAlliance = Optional.empty();

  // SysId logging variables to avoid creating new objects every loop
  private final MutVoltage sysIdVoltage = Volts.mutable(0);
  private final MutDistance sysIdDistance = Meters.mutable(0);
  private final MutLinearVelocity sysIdLinVel = MetersPerSecond.mutable(0);
  private final SysIdRoutine driveSysId;

  private final TalonFXTuner driveTuner;
  private final SparkMaxTuner steerTuner;

  /**
   * Creates a new swerve DriveSubsystem.
   */
  public DriveSubsystem() {
    // Create the gyro
    gyro = new Navx2Gyro();

    // Initialize swerve modules
    modules = new DriveModule[] {
      new DriveModule(
        "FL",
        CANConstants.kFrontLeftDriveID,
        CANConstants.kFrontLeftSteerID,
        DriveConstants.kFrontLeftDriveInverted,
        DriveConstants.kFrontLeftSteerInverted,
        AnalogConstants.kFrontLeftAbsEncoderID,
        DriveConstants.kFrontLeftAbsEncoderOffsetRadians,
        DriveConstants.kFrontLeftAbsEncoderInverted
      ),
      new DriveModule(
        "FR",
        CANConstants.kFrontRightDriveID,
        CANConstants.kFrontRightSteerID,
        DriveConstants.kFrontRightDriveInverted,
        DriveConstants.kFrontRightSteerInverted,
        AnalogConstants.kFrontRightAbsEncoderID,    
        DriveConstants.kFrontRightAbsEncoderOffsetRadians,
        DriveConstants.kFrontRightAbsEncoderInverted
      ),
      new DriveModule(
        "BL",
        CANConstants.kBackLeftDriveID,
        CANConstants.kBackLeftSteerID,
        DriveConstants.kBackLeftDriveInverted,
        DriveConstants.kBackLeftSteerInverted,
        AnalogConstants.kBackLeftAbsEncoderID,
        DriveConstants.kBackLeftAbsEncoderOffsetRadians,
        DriveConstants.kBackLeftAbsEncoderInverted
      ),
      new DriveModule(
        "BR",
        CANConstants.kBackRightDriveID,
        CANConstants.kBackRightSteerID,
        DriveConstants.kBackRightDriveInverted,
        DriveConstants.kBackRightSteerInverted,
        AnalogConstants.kBackRightAbsEncoderID,
        DriveConstants.kBackRightAbsEncoderOffsetRadians,
        DriveConstants.kBackRightAbsEncoderInverted
      )
    };
    for (var module : modules) {
      module.periodic();
    }

    // Configure SysId routine for drive characterization
    driveSysId = new SysIdRoutine(
      new SysIdRoutine.Config(Volts.per(Second).of(1.0), Volts.of(7.0), Seconds.of(10.0)),
      new SysIdRoutine.Mechanism(
        volts -> {
          for (var m : modules) {
            m.setSteerAngle(0.0); // hold straight
            m.setDriveVoltage(volts.in(Volts));
          }
        },
        log -> {
          for (var m : modules) {
            log.motor("drive-" + m.getName())
              .voltage(sysIdVoltage.mut_replace(m.getDriveVoltage(), Volts))
              .linearPosition(sysIdDistance.mut_replace(m.getDrivePositionMeters(), Meters))
              .linearVelocity(sysIdLinVel.mut_replace(m.getDriveVelocityMPS(), MetersPerSecond));
          }
        },
        this
      )
    );

    // Live-tunable gains, shared by all four modules (only active per TuningConstants rules)
    driveTuner = new TalonFXTuner(
      "Drive",
      TuningConstants.kTuneDrive,
      new Slot0Configs()
        .withKP(DriveConstants.kDriveKP)
        .withKI(DriveConstants.kDriveKI)
        .withKD(DriveConstants.kDriveKD)
        .withKS(DriveConstants.kDriveKS)
        .withKV(DriveConstants.kDriveKV)
        .withKA(DriveConstants.kDriveKA),
      false,
      Arrays.stream(modules).map(DriveModule::getDriveMotor).toArray(TalonFX[]::new)
    );

    steerTuner = new SparkMaxTuner(
      "Steer",
      TuningConstants.kTuneDrive,
      new SparkMaxTuner.Gains(
        DriveConstants.kSteerKP,
        DriveConstants.kSteerKI,
        DriveConstants.kSteerKD,
        DriveConstants.kSteerKS,
        DriveConstants.kSteerKV,
        DriveConstants.kSteerKA,
        0.0
      ),
      false,
      Arrays.stream(modules).map(DriveModule::getSteerMotor).toArray(SparkMax[]::new)
    );

    // Cache the initial odometry angle and module positions
    odometryAngle = gyro.getAngle();
    gyroWasReady = gyro.isReady();
    lastPositions = getModulePositions();

    // Initialize swerve drive kinematics
    kinematics = new SwerveDriveKinematics(DriveConstants.kSwerveModuleTranslations);
    
    // Initialize pose estimator for vision integration
    poseEstimator = new SwerveDrivePoseEstimator(
      kinematics,                               // The kinematics object
      odometryAngle,                            // The current gyro angle
      getModulePositions(),                     // The current module positions
      getSeedPose(),                            // Will be updated by auto and vision      
      VecBuilder.fill(0.1, 0.1, 0.1),  // State std devs (x, y, heading)
      VecBuilder.fill(0.9, 0.9, 1e6)   // Vision std devs (increase these if vision is jumpy)
    );

    // Initialize the swerve setpoint generator
    setpointGenerator = new SwerveSetpointGenerator(
      DriveConstants.kRobotConfig, // The robot configuration. This is the same config used for generating trajectories and running path following commands.
      DriveConstants.kSteerMaxAngularSpeedRadsPerSecond // The max rotation velocity of a swerve module steer motor in radians per second.
    );
    
    // Initialize the drive setpoint
    driveSetpoint = new SwerveSetpoint(new ChassisSpeeds(), getModuleStates(), kZeroFeedforwards);

    // Configure AutoBuilder for path following
    AutoBuilder.configure(
      this::getPose, // Robot pose supplier
      this::resetOdometry, // Method to reset odometry (will be called if your auto has a starting pose)
      this::getRobotRelativeSpeeds, // ChassisSpeeds supplier
      (speeds, feedforwards) -> driveRobotRelative(speeds, feedforwards), // Method that will drive the robot given ChassisSpeeds & feedforwards
      new PPHolonomicDriveController(
        new PIDConstants(5.0, 0.0, 0.0), // Translation
        new PIDConstants(5.0, 0.0, 0.0)  // Rotation
      ),
      DriveConstants.kRobotConfig, // Robot configuration
      Utils::isRedAlliance, // Method to flip path based on alliance color
      this // Reference to this subsystem to set requirements
    );

    // Simulation: start the "true" pose tracker at the same place as the estimator
    if (RobotBase.isSimulation()) {
      simTruthOdometry = new SwerveDriveOdometry(kinematics, gyro.getAngle(), getModulePositions(), getSeedPose());
    }

    // Add data to dashboard
    SmartDashboard.putData("Drive", this);
    SmartDashboard.putData("Drive/Field", field2d);

    // Output initialization progress
    Utils.logInfo("Drive subsystem initialized");
  }

  @Override
  public void periodic() {
    // Update the tuners for live PID tuning
    driveTuner.update();
    steerTuner.update();

    // Run the gyro's periodic method
    gyro.periodic();

    // Call each swerve module's periodic before updating the pose estimate since 
    // they calculate and cache their state/position in their periodics and the 
    // pose estimator uses the cached positions in its update.
    for (var module : modules) {
      module.periodic();
    }

    // Update odometry
    SwerveModulePosition[] positions = getModulePositions();
    poseEstimator.updateWithTime(Timer.getFPGATimestamp(), updateOdometryAngle(positions), positions);
        
    // Cache chassis speeds once per loop so callers don't recompute them
    robotRelativeSpeeds = kinematics.toChassisSpeeds(getModuleStates());
    fieldRelativeSpeeds = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelativeSpeeds, getHeading());

    // Update field visualization
    field2d.setRobotPose(getPose());

    // Simulation: track the true pose (no vision) and show it on the field
    if (simTruthOdometry != null) {
      simTruthOdometry.update(gyro.getAngle(), getModulePositions());
      field2d.getObject("SimTruth").setPose(simTruthOdometry.getPoseMeters());
    }
  }

  @Override
  public void simulationPeriodic() {
    // Advance every module's motor/wheel physics, then read the results back immediately
    for (int i = 0; i < 4; i++) {
      modules[i].simulationPeriodic(DriveConstants.kPeriodicTimeSeconds);
      simStates[i] = modules[i].getSimulatedState();
    }

    // Derive rotation from this loop's updated wheel states rather than the cached
    // robotRelativeSpeeds, which were computed before the physics step.
    double omega = kinematics.toChassisSpeeds(simStates).omegaRadiansPerSecond;
    gyro.simulate(omega, DriveConstants.kPeriodicTimeSeconds);
  }

  /**
   * SIMULATION ONLY: Gets the robot's true pose, from wheel odometry that ignores vision.
   * Feed this to a vision simulation (e.g. PhotonVision's VisionSystemSim) so simulated 
   * cameras "see" from where the robot really is, not where the estimator thinks it is.
   * @return The true pose, or the estimated pose when running on a real robot
   */
  public Pose2d getSimTruthPose() {
    return simTruthOdometry != null ? simTruthOdometry.getPoseMeters() : getPose();
  }

  // ----------------------------------------------------------------------------------------
  // Private state methods
  // ----------------------------------------------------------------------------------------

  /**
   * Drive the robot using the given robot-relative chassis speeds & feedforward forces.
   * This overload is used by AutoBuilder and Pathlanner path following commands. 
   * @param speeds The desired robot-relative speeds
   * @param feedforwards Optional module feedforward forces (e.g. from PathPlanner).
   */
  private void driveRobotRelative(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
    // Use periodic time for skew compensation to avoid double discretization
    driveRobotRelative(speeds, feedforwards, DriveConstants.kPeriodicTimeSeconds);
  }

  /**
   * Drive the robot using the given robot-relative chassis speeds.
   * @param speeds The desired robot-relative speeds
   * @param feedforwards Optional module feedforward forces (e.g. from PathPlanner).
   * @param skewLookaheadSeconds The lookahead time for skew compensation
   */
  private void driveRobotRelative(ChassisSpeeds speeds, DriveFeedforwards feedforwards, double skewLookaheadSeconds) {
    // Drive with setpoint generator if necessary
    if (DriveConstants.kUseSetpointGenerator) {
      driveWithSetpointGenerator(speeds);
      return;
    }

    // Reject non-finite input. Bad speeds also invalidates any feedforwards that came with them.
    boolean validSpeeds = isValidSpeeds(speeds);
    if (!validSpeeds) {
      speeds = new ChassisSpeeds();
    }

    // Fall back to zero feedforward if the speeds were bad or the forces are unusable
    DriveFeedforwards ff = (validSpeeds && isValidFeedforwards(feedforwards)) ? feedforwards : kZeroFeedforwards;
    
    // Get the linear feedforward forces for each module (FL, FR, BL, BR)
    Force[] desiredForces = ff.linearForces();

    // Compensate for skew when translating and rotating simultaneously
    speeds = ChassisSpeeds.discretize(speeds, skewLookaheadSeconds);

    // Compute the desired swerve module states from the chassis speeds
    SwerveModuleState[] desiredStates = kinematics.toSwerveModuleStates(speeds);

    // DesaturateWheelSpeeds scales every module by the same factor, so compute
    // that factor up front and apply it to the feedforward forces as well
    double maxRequested = 0.0;
    for (SwerveModuleState s : desiredStates) {
      maxRequested = Math.max(maxRequested, Math.abs(s.speedMetersPerSecond));
    }
    double desatScale = maxRequested > DriveConstants.kMaxSpeedMetersPerSecond
      ? DriveConstants.kMaxSpeedMetersPerSecond / maxRequested
      : 1.0;

    // Desaturate the wheel speeds to ensure they are within the maximum allowed speed
    SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);

    // Set each swerve module state
    setModuleStates(desiredStates, desiredForces, desatScale);
  }
  
  /**
   * Drives the robot using a SwerveSetpoint, which includes 
   * both desired chassis speeds and feedforward forces.
   * @param setpoint The desired swerve setpoint
   */
  private void driveWithSetpointGenerator(ChassisSpeeds speeds) {
    // Skip if the setpoint generator is disabled
    if (!DriveConstants.kUseSetpointGenerator) {
      driveRobotRelative(speeds, kZeroFeedforwards);
      return;
    }

    // Reject non-finite input before it reaches either path
    if (!isValidSpeeds(speeds)) {
      speeds = new ChassisSpeeds();
    }

    // Create a new drive setpoint based on the current drive setpoint & the desired chassis speeds.
    driveSetpoint = setpointGenerator.generateSetpoint(driveSetpoint, speeds, DriveConstants.kPeriodicTimeSeconds);
    
    // If the generator produced garbage, set the setpoint to zero speeds and zero feedforward forces
    if (!isValidSpeeds(driveSetpoint.robotRelativeSpeeds())) {
      SwerveModuleState[] stopped = getModuleStates();
      for (var s : stopped) {
        s.speedMetersPerSecond = 0.0;
      }
      driveSetpoint = new SwerveSetpoint(new ChassisSpeeds(), stopped, kZeroFeedforwards);
    }

    // Set each swerve module state
    setModuleStates(
      driveSetpoint.moduleStates(), 
      driveSetpoint.feedforwards().linearForces(), 
      1.0
    );
  }

  /**
   * Sends module states to the modules after aligning them with each module's CURRENT angle:
   * optimizes (shortest rotation, possibly reversing drive direction), then cosine-scales
   * the speed. The feedforward force gets the same flip and scaling as the speed.
   * Never mutates the inputs, so it is safe to pass the setpoint generator's stored setpoint.
   * @param requested Desired module states (FL, FR, BL, BR)
   * @param forces Feedforward force per module (same order)
   * @param ffScale Extra scale for the feedforward, e.g. a desaturation factor (1.0 if none)
   */
  private void setModuleStates(SwerveModuleState[] requested, Force[] forces, double ffScale) {
    // Set each module's desired state
    for (int i = 0; i < 4; i++) {
      // Get the current angle of the module to optimize against
      Rotation2d current = modules[i].getState().angle;

      // Copy so the caller's (or generator's) objects are untouched
      SwerveModuleState s = new SwerveModuleState(requested[i].speedMetersPerSecond, requested[i].angle);

      // Must be computed BEFORE optimize(), which flips the angle by 180° and negates the speed
      boolean flipped = Math.abs(s.angle.minus(current).getDegrees()) > 90.0;

      // Optimize the requested state against the current angle to minimize  
      // rotation and possibly reverse the drive direction
      s.optimize(current);

      // Cosine scale the speed based on how far the requested angle is from the current angle.
      s.cosineScale(current);

      // Feedforward follows the same flip and cosine scaling as the speed
      double scale = ffScale * (flipped ? -1.0 : 1.0) * s.angle.minus(current).getCos();

      // Anti-jitter: below ~1% of max speed the requested angle is mostly noise.
      // Uses the REQUESTED speed (before cosine scaling) so modules can still rotate from rest.
      boolean updateSteer = Math.abs(requested[i].speedMetersPerSecond)
        > DriveConstants.kMaxSpeedMetersPerSecond * DriveConstants.kSteerAntiJitterSpeedFraction;

      // Set the desired state and feedforward for the current module, 
      // applying the calculated scale to the feedforward force
      modules[i].setDesiredState(s, forces[i].times(scale), updateSteer);
    }
  }

  /**
   * Validates that the given chassis speeds are finite numbers (not NaN or infinite).
   * @param speeds The robot-relative chassis speeds to validate
   * @return True if all speeds are finite, false otherwise
   */
  private boolean isValidSpeeds(ChassisSpeeds speeds) {
    if (
      speeds == null ||
      !Double.isFinite(speeds.vxMetersPerSecond) ||
      !Double.isFinite(speeds.vyMetersPerSecond) ||
      !Double.isFinite(speeds.omegaRadiansPerSecond)
    ) {
      return false;
    }
    return true;
  }

  /**
   * Validates that the given feedforward forces are finite numbers 
   * (not NaN or infinite) and of the correct length.
   * @param feedforwards The feedforward forces to validate
   * @return True if the feedforwards are valid, false otherwise
   */
  private static boolean isValidFeedforwards(DriveFeedforwards feedforwards) {
    if (feedforwards == null) {
      return false;
    }
    Force[] forces = feedforwards.linearForces();
    if (forces == null || forces.length != 4) {
      return false;
    }
    for (Force f : forces) {
      if (!Double.isFinite(f.in(Newtons))) {
        return false;
      }
    }
    return true;
  }

  /**
   * Set each swerve module to brake/coast mode
   * @param brake True to enable motor brake, false for coast
   */
  private void setMotorBrake(boolean brake) {
    if (brake == this.brakeMode) return;
    this.brakeMode = brake;
    for (var module : modules) {
      module.setMotorBrake(this.brakeMode);
    }
  }

  /**
   * Resets odometry to a specific pose and resets module encoders.
   * NOTE: Should never need to call this if vision is working properly.
   */
  private void resetOdometry(Pose2d pose) {
    Pose2d target = pose == null ? getSeedPose() : pose;
    poseEstimator.resetPosition(odometryAngle, getModulePositions(), target);

    // In simulation there is no other way to place the robot, so teleport the true pose too
    if (simTruthOdometry != null) {
      simTruthOdometry.resetPosition(gyro.getAngle(), getModulePositions(), target);
    }
  }

  /**
   * Resets ONLY the heading of the pose estimate to the alliance-forward direction, 
   * keeping the estimated translation. Use when the driver points the robot away 
   * from their driver station and needs to re-establish field-relative "forward".
   * The alliance is read when this runs, not when the command is built.
   */
  private void resetHeading() {
    poseEstimator.resetPosition(
      odometryAngle, 
      getModulePositions(), 
      new Pose2d(getPose().getTranslation(), getSeedPose().getRotation())
    );
  }

  /**
   * Seeds the pose heading to the alliance-forward direction once per alliance. The alliance is
   * often unknown when the drive subsystem is constructed and can change between matches without
   * a code restart, so this runs from disabledPeriodic() (and the auto/teleop init as a backstop).
   * It is a no-op until the alliance is known and after the heading was seeded for that alliance,
   * so it never fights vision or the driver's manual heading reset. Assumes the robot is placed
   * facing away from its driver station, as at the start of a match.
   */
  public void seedHeadingForAlliance() {
    // Don't seed (or cache the alliance) until the gyro angle is stable
    if (!gyro.isStable()) {
      return;
    }
    
    Optional<Alliance> alliance = DriverStation.getAlliance();
    if (alliance.isEmpty() || alliance.equals(seededAlliance)) {
      return;
    }

    // In sim there is no real position to preserve, so seed the whole pose.
    // On a real robot, only do this if vision hasn't given us a position yet.
    if (RobotBase.isSimulation() || acceptedVisionCount == 0) {
      // seed the whole pose
      resetOdometry(getSeedPose());
    } else {
      // reads the current alliance but keeps the translation estimate
      resetHeading();
    }
    
    // cache the alliance so we don't re-seed until it changes
    seededAlliance = alliance;
  }

  /** 
   * Updates the odometry angle based on the gyro if it is healthy, 
   * or wheel-derived rotation if the gyro is lost.
   * @param positions The current module positions
   * @return The updated odometry angle as a Rotation2d
   */
  private Rotation2d updateOdometryAngle(SwerveModulePosition[] positions) {
    boolean ready = gyro.isReady();

    if (ready) {
      Rotation2d gyroAngle = gyro.getAngle();

      // The gyro just came back (boot calibration finished, or it dropped out and returned).
      // Its yaw may have reset to zero, which the estimator would treat as real rotation.
      // Rebuild the estimator around the new gyro angle but keep the pose we already had,
      // so heading stays continuous with what the wheels were tracking.
      if (!gyroWasReady) {
        poseEstimator.resetPosition(gyroAngle, positions, getPose());
        Utils.logWarning("Gyro recovered: pose re-anchored");
      }

      odometryAngle = gyroAngle;
    } else {
      // Gyro lost: integrate rotation from the wheels
      Twist2d twist = kinematics.toTwist2d(lastPositions, positions);
      odometryAngle = odometryAngle.plus(Rotation2d.fromRadians(twist.dtheta));
    }

    gyroWasReady = ready;
    lastPositions = getModulePositions();
    return odometryAngle;
  }

  /**
   * Gets the current heading of the robot from the pose estimator.
   * This is what should be fed into the drive (auto and teleop)
   * functions when calculating chassis speeds & module states.
   * @return Current heading as a Rotation2d
   */
  private Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /**
   * Gets the default starting pose based on alliance color.
   * This is used to seed the pose estimator at the start of a match if no vision is available.
   * @return The default starting Pose2d
   */
  private Pose2d getSeedPose() {
    return Utils.isRedAlliance() ? DriveConstants.kRedSeedPose : DriveConstants.kBlueSeedPose;
  }

  /**
   * Gets the current pose of the robot as measured by odometry and vision fusion.
   * @return Current pose 
   */
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /**
   * Gets the current robot-relative chassis speeds
   * @return Current robot-relative ChassisSpeeds
   */
  private ChassisSpeeds getRobotRelativeSpeeds() {
    return robotRelativeSpeeds;
  }

  /**
   * Gets the current field-relative chassis speeds
   * @return Current field-relative ChassisSpeeds
   */
  public ChassisSpeeds getFieldRelativeSpeeds() {
    return fieldRelativeSpeeds;
  }

  /**
   * Gets the current module states
   * @return Array of current SwerveModuleStates
   */
  private SwerveModuleState[] getModuleStates() {
    return new SwerveModuleState[] {
      modules[0].getState(),  // front left
      modules[1].getState(),  // front right
      modules[2].getState(),  // back left
      modules[3].getState()   // back right
    };
  }

  /**
   * Gets the current module positions
   * @return Array of current SwerveModulePositions
   */
  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      modules[0].getPosition(), // front left
      modules[1].getPosition(), // front right
      modules[2].getPosition(), // back left
      modules[3].getPosition()  // back right
    };
  }

  /**
   * Gets whether the gyro is connected and functional
   * @return True if the gyro is connected and functional, false otherwise
   */
  private boolean isGyroConnected() {
    return gyro != null && gyro.isStable();
  }

  /**
   * Gets whether field-relative driving is enabled
   * @return Field-relative status
   */
  private boolean isFieldRelative() {
    return fieldRelative && isGyroConnected();
  }

  /**
   * Gets whether slow mode is enabled
   * @return Slow mode status
   */
  private boolean isSlowMode() {
    return slowMode;
  }
  
  /**
   * Gets whether brake mode is enabled
   * @return Brake mode status
   */
  private boolean isBrakeMode() {
    return brakeMode;
  }

  /**
   * Calculates the distance from the current pose to a target pose.
   * @param target The target to calculate distance to
   * @return The distance to the target pose
   */
  private double distanceTo(Pose2d targetPose) {
    return getPose().getTranslation().getDistance(targetPose.getTranslation());
  }

  /**
   * Checks if the robot is at a target pose within a certain tolerance.
   * @param target The target pose to check against
   * @return True if the robot is within the tolerance of the target pose, false otherwise
   */
  private boolean isAtPose(Pose2d target) {
    Pose2d pose = getPose();
    return pose.getTranslation().getDistance(target.getTranslation()) <= DriveConstants.kAlignTranslationToleranceMeters
      && Math.abs(pose.getRotation().minus(target.getRotation()).getRadians()) <= DriveConstants.kAlignRotationToleranceRadians;
  }

  // ---------------------------------------------------------------------------------------
  // Public triggers that expose private state
  // ---------------------------------------------------------------------------------------

  public final Trigger isFieldRelativeTrigger = new Trigger(this::isFieldRelative)
    .debounce(0.05, DebounceType.kBoth);
    
  public final Trigger isSlowModeTrigger = new Trigger(this::isSlowMode)
    .debounce(0.05, DebounceType.kBoth);
    
  public final Trigger isBrakeModeTrigger = new Trigger(this::isBrakeMode)
    .debounce(0.05, DebounceType.kBoth);

  // ----------------------------------------------------------------------------------------
  // Public methods to run at different phases of the match (autonomous, teleop, post match)
  // ----------------------------------------------------------------------------------------

  /**
   * Initializes the drive subsystem at the start of the autonomous phase.
   * Should be called from Robot.autonomousInit() or a command scheduler binding.
   */
  public void autonomousInit() {
    // Never start a match in coast (pit toggle may have been left on)
    if (!brakeMode) {
      setMotorBrake(true);
    }

    // Backstop in case the alliance only became known after the last disabledPeriodic()
    seedHeadingForAlliance();

    // Reset drive setpoint for setpoint generator
    driveSetpoint = new SwerveSetpoint(new ChassisSpeeds(), getModuleStates(), kZeroFeedforwards);
    
    // Reset state variables
    fieldRelative = true;
    slowMode = false;

    // Log initialization
    Utils.logInfo("Drive subsystem initialized for autonomous");
  }

  /**
   * Initializes the drive subsystem at the start of the teleop phase.
   * Should be called from Robot.teleopInit() or a command scheduler binding.
   */
  public void teleopInit() {
    // Never start a match in coast (pit toggle may have been left on)
    if (!brakeMode) {
      setMotorBrake(true);
    }

    // Backstop (no-op if already seeded for this alliance, e.g. after autonomous)
    seedHeadingForAlliance();

    // Reset drive setpoint for setpoint generator
    driveSetpoint = new SwerveSetpoint(new ChassisSpeeds(), getModuleStates(), kZeroFeedforwards);
    
    // Reset state variables
    fieldRelative = true;
    slowMode = false;
  
    // Log initialization
    Utils.logInfo("Drive subsystem initialized for teleop");
  }

  /**
   * Initializes the drive subsystem for post match (disabled) state.
   * Should be called from Robot.postMatch() or a command scheduler binding.
   */
  public void postMatch() {
    // Never end a match in coast (pit toggle may have been left on)
    if (!brakeMode) {
      setMotorBrake(true);
    }

    // Log initialization
    Utils.logInfo("Drive subsystem initialized for post match");
  }

  /**
   * Seconds since the pose estimator last accepted a vision measurement.
   * @return Seconds since the last accepted vision fix, or infinity if there has been none
   */
  public double getSecondsSinceVisionFix() {
    return Double.isNaN(lastAcceptedVisionSeconds)
      ? Double.POSITIVE_INFINITY
      : Timer.getFPGATimestamp() - lastAcceptedVisionSeconds;
  }

  /**
   * Add a vision measurement to the pose estimator with validation and filtering.
   * This method can be called by the VisionSubsystem whenever a new vision 
   * measurement is available.
   * @param visionPose The vision pose to add
   * @param timestamp The timestamp of the vision measurement
   * @param stdDevs The standard deviations of the vision measurement
   */
  public void addVisionMeasurement(Pose2d visionPose, double timestamp, double[] stdDevs) {
    // Get current time
    double now = Timer.getFPGATimestamp();

    try {      
      // Validate components
      if (visionPose == null || stdDevs == null || stdDevs.length < 3) {
        rejectedVisionCount++;
        return;
      }

      // Reject timestamps older than 0.3 seconds
      if ((now - timestamp) > DriveConstants.kVisionMeasurementMaxAge) {
        rejectedVisionCount++;
        return;
      }

      // Reject timestamps from the future
      if (timestamp > now) {
        rejectedVisionCount++;
        return;
      }

      // Reject measurements taken while moving or rotating fast (motion blur degrades tag corners).
      // Uses measured (not commanded) robot-relative speeds from the modules.
      ChassisSpeeds speeds = getRobotRelativeSpeeds();
      double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
      double angularSpeed = Math.abs(speeds.omegaRadiansPerSecond);
      if (
        angularSpeed > DriveConstants.kVisionMaxAngularVelocityRadPerSec ||
        linearSpeed > DriveConstants.kVisionMaxLinearVelocityMetersPerSec
      ) {
        blurRejectedVisionCount++;
        return;
      }

      // Reject large translation jumps, UNLESS we haven't accepted any vision yet, or the same
      // jump has persisted at a consistent location for kVisionJumpOverrideSeconds (genuine drift).
      // A single bad camera can't win: any accepted measurement from a good camera resets the streak.
      double translationDistance = getPose().getTranslation().getDistance(visionPose.getTranslation());
      boolean isJump = translationDistance > DriveConstants.kVisionMaxTranslationJumpMeters;

      if (isJump && acceptedVisionCount > 0) {
        Translation2d jumpTo = visionPose.getTranslation();
        boolean sameStreak = lastRejectedJump != null
          && lastRejectedJump.getDistance(jumpTo) < DriveConstants.kVisionJumpConsistencyMeters;

        if (!sameStreak || Double.isNaN(jumpStreakStartSeconds)) {
          jumpStreakStartSeconds = now;   // new streak
        }

        lastRejectedJump = jumpTo;

        if (now - jumpStreakStartSeconds < DriveConstants.kVisionJumpOverrideSeconds) {
          rejectedVisionCount++;
          return;
        }
        // Persisted and consistent: fall through and accept
      }

      // If we make it here => add vision measurement to pose estimator
      poseEstimator.addVisionMeasurement(
        visionPose,
        timestamp,
        VecBuilder.fill(stdDevs[0], stdDevs[1], stdDevs[2])
      );

      // Increment the count of accepted vision measurements for monitoring purposes
      acceptedVisionCount++;
      lastAcceptedVisionSeconds = now;

      // Any accepted measurement ends the current jump streak
      jumpStreakStartSeconds = Double.NaN;
      lastRejectedJump = null;
    } catch (Exception ex) {
      Utils.logError("Error adding vision measurement: " + ex.getMessage());
    }
  }

  // ----------------------------------------------------------------------------------------
  // SysId Command Factories
  // ----------------------------------------------------------------------------------------

  /**
   * Creates a command to run the SysId drive characterization routine.
   * @param d The direction of the characterization (forward, backward, left, right)
   * @return A command that runs the SysId routine
   */
  public Command sysIdDriveQuasistatic(SysIdRoutine.Direction d) { 
    return driveSysId.quasistatic(d); 
  }    
  
  /**
   * Creates a command to run the SysId drive characterization routine.
   * @param d The direction of the characterization (forward, backward, left, right)
   * @return A command that runs the SysId routine
   */
  public Command sysIdDriveDynamic(SysIdRoutine.Direction d) { 
    return driveSysId.dynamic(d); 
  }

  // ---------------------------------------------------------------------------------------
  // Public Command Factory Methods
  // ---------------------------------------------------------------------------------------

  /**
   * Drive the robot using the raw joystick inputs.
   * This function applies deadbands, shaping, and slow mode scaling. 
   * Joystick inputs are converted to robot chassis speeds in m/s and rad/s.
   * Field relative driving is automatically disabled if the gyro is disconnected. 
   * @param xSpeedSupplier Speed in x direction (-1 to 1)
   * @param ySpeedSupplier Speed in y direction (-1 to 1)
   * @param rSpeedSupplier Rotation speed (-1 to 1)
   */
  public Command driveCommand(
    DoubleSupplier xSpeedSupplier,
    DoubleSupplier ySpeedSupplier,
    DoubleSupplier rSpeedSupplier
  ) {
    return startRun(
      () -> {
        // Seed the limiters with the robot's current motion so retaking control
        // (e.g. after an align command) doesn't hitch. The limiters work in the
        // driver's stick frame, which for field-relative means undoing the red-alliance flip.
        ChassisSpeeds current;
        if (isFieldRelative()) {
          int invert = Utils.isRedAlliance() ? -1 : 1;
          ChassisSpeeds fs = getFieldRelativeSpeeds();
          current = new ChassisSpeeds(
            fs.vxMetersPerSecond * invert,
            fs.vyMetersPerSecond * invert,
            fs.omegaRadiansPerSecond
          );
        } else {
          current = getRobotRelativeSpeeds();
        }
        translationLimiter.reset(new Translation2d(current.vxMetersPerSecond, current.vyMetersPerSecond));
        rLimiter.reset(current.omegaRadiansPerSecond);

        // Reset the drive setpoint to the current speeds and module states so that
        // the setpoint generator doesn't try to "catch up" to a stale setpoint.
        if (DriveConstants.kUseSetpointGenerator) {
          driveSetpoint = new SwerveSetpoint(getRobotRelativeSpeeds(), getModuleStates(), kZeroFeedforwards);
        }
      },
      () -> {
        // Get raw joystick inputs from the suppliers every cycle
        double rawX = MathUtil.clamp(xSpeedSupplier.getAsDouble(), -1.0, 1.0);
        double rawY = MathUtil.clamp(ySpeedSupplier.getAsDouble(), -1.0, 1.0);
        double rawR = MathUtil.clamp(rSpeedSupplier.getAsDouble(), -1.0, 1.0);

        double magnitude = Math.hypot(rawX, rawY);
        double xSpeed = 0;
        double ySpeed = 0;

        // Apply circular deadband for translation
        if (magnitude > DriveConstants.kJoystickDeadband) {
          // Rescale so speed starts at 0 at the edge of the deadband
          double clippedMagnitude = MathUtil.clamp(
            (magnitude - DriveConstants.kJoystickDeadband) / (1.0 - DriveConstants.kJoystickDeadband),
            0.0, 
            1.0
          );

          // Apply squaring/cubing to the clipped magnitude
          double curvedMagnitude = Math.pow(clippedMagnitude, DriveConstants.kJoystickInputExponent);

          // Re-apply the direction to the new magnitude
          xSpeed = (rawX / magnitude) * curvedMagnitude;
          ySpeed = (rawY / magnitude) * curvedMagnitude;
        }

        // Apply 1D deadband and squaring for rotation
        double rSpeed = MathUtil.applyDeadband(rawR, DriveConstants.kJoystickDeadband);
        rSpeed = Math.copySign(Math.pow(Math.abs(rSpeed), DriveConstants.kJoystickInputExponent), rSpeed);

        // Slow mode caps the top speed instead of scaling the stick, so it stays the same
        // if kMaxSpeedMetersPerSecond changes. min() keeps loft-mode (low max speed) honest.
        boolean slow = isSlowMode();
        double maxSpeed = slow
          ? Math.min(DriveConstants.kSlowModeMaxSpeedMetersPerSecond, DriveConstants.kMaxSpeedMetersPerSecond)
          : DriveConstants.kMaxSpeedMetersPerSecond;
        double maxRot = slow
          ? Math.min(DriveConstants.kSlowModeMaxAngularSpeedRadsPerSecond, DriveConstants.kMaxAngularSpeedRadsPerSecond)
          : DriveConstants.kMaxAngularSpeedRadsPerSecond;

        // Convert the joystick's -1..1 to m/s and rad/s
        double xSpeedMPS = xSpeed * maxSpeed;
        double ySpeedMPS = ySpeed * maxSpeed;
        double rSpeedRad = rSpeed * maxRot;

        // Slew rate limit in physical units (after slow mode, so toggling it ramps smoothly)
        if (!DriveConstants.kUseSetpointGenerator) {
          Translation2d limited = translationLimiter.calculate(new Translation2d(xSpeedMPS, ySpeedMPS));
          xSpeedMPS = limited.getX();
          ySpeedMPS = limited.getY();
          rSpeedRad = rLimiter.calculate(rSpeedRad);
        }

        // Create robot-relative chassis speeds
        ChassisSpeeds chassisSpeeds;
        if (isFieldRelative()) {
          // Invert translation inputs for red alliance so that pushing the joystick
          // forward always moves the robot away from the driver station
          int invert = Utils.isRedAlliance() ? -1 : 1;

          // Convert field-relative speeds to robot-relative speeds
          chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            xSpeedMPS * invert,
            ySpeedMPS * invert,
            rSpeedRad,
            getHeading()
          );
        } else {
          // Use robot-relative speeds directly
          chassisSpeeds = new ChassisSpeeds(xSpeedMPS, ySpeedMPS, rSpeedRad);
        }

        // Drive the robot with robot-relative speeds
        driveRobotRelative(chassisSpeeds, null, DriveConstants.kSkewLookaheadSeconds);
      }
    )
    .withName("Drive_DriveManual");
  }

  /**
   * Creates a command to align the robot at a specified AprilTag. It extracts the
   * AprilTag pose from the field layout and computes a target pose for the robot
   * to drive to, with the specified offsets. The robot will face the AprilTag 
   * when it reaches the target pose.
   * Use case: Teleop auto-alignment in front of a specific "scoring" AprilTag
   * @param tagIdSupplier A supplier of the fiducial ID of the AprilTag to align with
   * @param xOffset The X offset from the tag in meters (positive is forward, negative is backward)
   * @param yOffset The Y offset from the tag in meters (positive is left, negative is right)
   * @return Command to align with the AprilTag
   */  
  public Command alignToTagCommand(
    IntSupplier tagIdSupplier, 
    DoubleSupplier xOffsetSupplier, 
    DoubleSupplier yOffsetSupplier
  ) {
    return pathfindToPoseCommand(() -> {
      int tagId = tagIdSupplier == null ? -1 : tagIdSupplier.getAsInt();
      double xOffset = xOffsetSupplier == null ? 0.0 : xOffsetSupplier.getAsDouble();
      double yOffset = yOffsetSupplier == null ? 0.0 : yOffsetSupplier.getAsDouble();

      // Ensure tagId is valid
      if (tagId < 0) {
        Utils.logError("alignToTag: invalid tagId");
        return null;
      }

      // Get the pose of the specified AprilTag from the field layout
      Optional<Pose3d> tag = FieldConstants.kFieldLayout.getTagPose(tagId);
      if (tag.isEmpty()) {
        Utils.logError("alignToTag: tag " + tagId + " not in field layout");
        return null;
      }

      // Robot faces the tag with the specified offsets
      // Ensure the offset accounts for 1/2 the robot length + bumper
      // to avoid smashing into the tag or the wall behind it
      return tag.get().toPose2d().transformBy(new Transform2d(
        xOffset, 
        yOffset, 
        Rotation2d.k180deg
      ));
    });
  }

  /**
   * Creates a command to drive to a specified pose using PathPlanner.
   * Use case: Teleop auto-alignment or quick, simple dynamic targets.
   * @param targetSupplier A supplier of a Pose2d to drive to
   * @return Command to drive via PathPlanner to the target pose
   */
  public Command pathfindToPoseCommand(Supplier<Pose2d> targetSupplier) {
    // Deferred command to get latest pose when scheduled
    // Set.of(this) ensures driveSubsystem is required
    return Commands.defer(() -> {
      // Get the target pose from the supplier when the command is scheduled
      Pose2d targetPose = targetSupplier == null ? null : targetSupplier.get();

      // Handle null target pose
      if (targetPose == null) {
        Utils.logError("pathfindToPose: target pose is null");
        return Commands.none();
      }

      // Create a staging pose to approach the target pose from a safe distance
      Pose2d stagingPose = targetPose.transformBy(new Transform2d(
        -DriveConstants.kStagingDistanceMeters, 
        0.0, 
        Rotation2d.kZero
      ));

      // Create a command to pathfind to the staging pose, 
      // unless we are already close enough to the target pose
      Command stagingCommand = AutoBuilder.pathfindToPose(
        stagingPose, 
        DriveConstants.kStagingConstraints, 
        DriveConstants.kStagingEndVelocityMPS
      ).unless(() -> distanceTo(targetPose) < DriveConstants.kStagingDistanceMeters + 0.3);

      // Create a command to pathfind precisely to the target pose
      Command preciseCommand = AutoBuilder.pathfindToPose(
        targetPose, 
        DriveConstants.kPrecisionConstraints, 
        0.0
      ).until(() -> isAtPose(targetPose));

      // Chain the staging and precise commands together with a timeout
      return stagingCommand
        .andThen(preciseCommand)
        .withTimeout(DriveConstants.kAlignTimeoutSeconds)
        .finallyDo(interrupted -> { if (!isAtPose(targetPose)) Utils.logWarning("Align missed target"); })
        .withName("Drive_PathfindToPose");
    }, Set.of(this));
  }

  /**
   * Creates a command to follow a pre-defined PathPlanner path by name.
   * The robot should already be at the starting pose of the path when this command is scheduled.
   * Use case: Fixed, predictable paths (usually in the Autonomous period)
   * @param pathName The name of the PathPlanner path to follow (without the .path extension)
   * @return Command to follow the specified PathPlanner path
   */
  public Command followPathCommand(String pathName) {
    try {
      // PathConstraints are defined in the path file / GUI
      return AutoBuilder.followPath(PathPlannerPath.fromPathFile(pathName))
        .withName("Drive_FollowPath_" + pathName);
    } catch (Exception ex) {
      Utils.logError("Drive_FollowPath_" + pathName + ": " + ex.getMessage());
      return Commands.none();
    }
  }

  /**
   * Creates a command to pathfind from current pose to a PathPlanner path and then follow it.
   * Use case: Entering a complex, multi-step autonomous sequence from an unpredictable spot.
   * @param pathName The name of the PathPlanner path to find then follow (without the .path extension)
   * @return Command to find then follow the specified PathPlanner path
   */
  public Command pathfindThenFollowPathCommand(String pathName) {
    try {
      // use the staging constraints for the pathfinding portion, 
      // then follow the path with its own constraints
      return AutoBuilder.pathfindThenFollowPath(
        PathPlannerPath.fromPathFile(pathName), 
        DriveConstants.kStagingConstraints
      )
      .withName("Drive_PathfindThenFollowPath_" + pathName);
    } catch (Exception ex) {
      Utils.logError("Drive_PathfindThenFollowPath_ " + pathName + ": " + ex.getMessage());
      return Commands.none();
    }
  }

  /**
   * Reset only the robot heading to face away from the alliance driver station,
   * leaving the translation estimate (vision/odometry) untouched.
   */
  public Command seedHeadingForAllianceCommand() {
    return runOnce(this::seedHeadingForAlliance)
      .ignoringDisable(true)
      .withName("Drive_SeedHeadingForAlliance");
  }

  /**
   * Driver-triggered heading reset. Unlike seedHeadingForAllianceCommand() this ALWAYS runs
   * (the seed method is a once-per-alliance no-op after the first seed). Sets the pose heading to
   * the alliance-forward direction and keeps the translation estimate. The driver must have the
   * robot pointed away from their driver station when pressing the button.
   * No subsystem requirement, so it never interrupts the drive command.
   */
  public Command resetHeadingCommand() {
    return Commands.runOnce(this::resetHeading)
      .ignoringDisable(true)
      .withName("Drive_ResetHeading");
  }

  /**
   * Reset the odometry to origin (0,0,0) with module encoder reset.
   * NOTE: Should never need to call this if vision is working properly.
   */
  public Command resetOdometryCommand() {
    // Evaluate the default pose when the command RUNS - the alliance is usually not 
    // known yet when bindings are created in the RobotContainer constructor.
    return runOnce(() -> resetOdometry(getSeedPose()))
      .ignoringDisable(true)
      .withName("Drive_ResetOdometry");
  }

  /**
   * Reset the odometry to a known pose.
   */
  public Command resetOdometryCommand(Pose2d pose) {
    return runOnce(() -> resetOdometry(pose))
      .ignoringDisable(true)
      .withName("Drive_ResetOdometry");
  }
  
  /**
   * Toggle motor brake mode
   */
  public Command toggleBrakeModeCommand() {
    return runOnce(() -> setMotorBrake(!brakeMode))
      .ignoringDisable(true)
      .withName("Drive_ToggleBrakeMode");
  }

  /**
   * Enables/disables field-relative driving mode
   */
  public Command toggleFieldRelativeCommand() {
    return runOnce(() -> this.fieldRelative = !this.fieldRelative)
      .ignoringDisable(true)
      .withName("Drive_ToggleFieldRelativeMode");
  }

  /**
   * Enable/disable slow mode
   * @param slowMode True to enable slow mode, false to disable
   */
  public Command setSlowModeCommand(boolean slowMode) {
    return runOnce(() -> this.slowMode = slowMode)
      .ignoringDisable(true)
      .withName("Drive_SetSlowMode");
  }

  /**
   * Updates SmartDashboard with subsystem telemetry
   */
  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);
    builder.addBooleanProperty("Field Relative", this::isFieldRelative, null);
    builder.addBooleanProperty("Slow Mode", this::isSlowMode, null);
    builder.addDoubleProperty("Accepted Vision Count", () -> Utils.showDouble(acceptedVisionCount), null);
    builder.addDoubleProperty("Rejected Vision Count", () -> Utils.showDouble(rejectedVisionCount), null);
    builder.addDoubleProperty("Blur Rejected Vision Count", () -> Utils.showDouble(blurRejectedVisionCount), null);
  }
}
