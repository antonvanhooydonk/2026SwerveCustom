// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathfindingCommand;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.Constants.USBConstants;
import frc.robot.commands.Feedback;
import frc.robot.commands.Scoring;
import frc.robot.shared.StartingPoseGuide;
import frc.robot.shared.Utils;
import frc.robot.subsystems.climber.ClimberSubsystem;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
import frc.robot.subsystems.feeder.FeederSubsystem;
import frc.robot.subsystems.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.led.LEDSubsystem;
import frc.robot.subsystems.rumble.RumbleSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;
import frc.robot.subsystems.vision.VisionSubsystem;

public class RobotContainer {
  // Driver controllers
  private final CommandXboxController driverXbox = new CommandXboxController(USBConstants.kDriverPort);
   
  // Subsystems
  // private final ClimberSubsystem climberSubsystem = new ClimberSubsystem();
  private final DriveSubsystem driveSubsystem = new DriveSubsystem();
  // private final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();
  // private final FeederSubsystem feederSubsystem = new FeederSubsystem();
  // private final FlywheelSubsystem flywheelSubsystem = new FlywheelSubsystem();
  // private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  private final LEDSubsystem ledSubsystem = new LEDSubsystem();
  private final RumbleSubsystem rumbleSubsystem = new RumbleSubsystem(driverXbox);
  // private final TurretSubsystem turretSubsystem = new TurretSubsystem();
  private final VisionSubsystem visionSubsystem = new VisionSubsystem(
    driveSubsystem::addVisionMeasurement, 
    driveSubsystem::getSimTruthPose
  );
 
  // Coordination command factories
  private final Feedback feedback = new Feedback(ledSubsystem, rumbleSubsystem);
  // private final Scoring scoring = new Scoring(
  //   driveSubsystem,
  //   feederSubsystem, 
  //   flywheelSubsystem,
  //   turretSubsystem
  // );

  // Auto choosers
  // NOTE: choosers hold plain values (delay seconds / PathPlanner auto names), NOT Command
  // instances. A Command can only be composed once, so reusing a chooser's instance in
  // andThen() throws the second time autonomous is enabled without a code restart.
  private final SendableChooser<Double> delayChooser = new SendableChooser<>();
  private final SendableChooser<String> autoChooser = new SendableChooser<>();

  // Track match state
  private boolean wasInAuto = false;
  private boolean wasInTeleop = false;

  // Starting pose guide for placing the robot on the field before a match.
  private final StartingPoseGuide startingPoseGuide = new StartingPoseGuide(
    autoChooser::getSelected, 
    driveSubsystem::getPose,
    driveSubsystem::getSecondsSinceVisionFix
  );

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // set our default driving method
    driveSubsystem.setDefaultCommand(driveSubsystem.driveCommand(
      () -> -1 * driverXbox.getLeftY(),
      () -> -1 * driverXbox.getLeftX(),
      () -> -1 * driverXbox.getRightX()
    ));

    // register named autos - do this BEFORE any PathPlanner autos are created
    registerNamedAutos();

    // configure auto routines
    configureAutos();

    // configure controller button bindings
    configureButtonBindings();

    // configure state event triggers
    configureEventTriggers();

    // preload PathPlanner Path finding
    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  /**
   * Register named commands to be used in PathPlanner autos.
   * Register named commands before the creation of any PathPlanner Autos or Paths. 
   * It is recommended to do this in RobotContainer, after subsystem 
   * initialization, but before the creation of any other commands.
   */
  private void registerNamedAutos() {
    NamedCommands.registerCommand("DRIVE_ALIGN_TO_TARGET", Commands.none());
    NamedCommands.registerCommand("AIM_AT_TARGET", Commands.none());
    NamedCommands.registerCommand("INTAKE_FUEL", Commands.none());
    NamedCommands.registerCommand("LAUNCH_FUEL", Commands.none());
    NamedCommands.registerCommand("PREPARE_TO_CLIMB", Commands.none());
    NamedCommands.registerCommand("CLIMB_LEVEL_1", Commands.none());
    NamedCommands.registerCommand("CLIMB_LEVEL_2", Commands.none());
  }

  /**
   * Configure the autonomous command chooser and delay chooser and add them to the dashboard.
   * This reads and warms up all the autos specified in the local array.
   */
  private void configureAutos() {
    // Explicitly add autos to the autoChooser. These can be simple autos that are
    // defined in our Autos.java or they can be PathPlanner autos located in the 
    // "/deploy/pathplanner/autos" directory. Use the auto name without the 
    // ".auto" extension for the second argument.
    autoChooser.setDefaultOption("No auto", "");
    addAutoToChooser("Example Auto", "Example Auto");
    
    // Add auto chooser to dashboard
    SmartDashboard.putData("Auto Command", autoChooser);

    // Configure the available auto delay options
    delayChooser.setDefaultOption("No delay", 0.0);
    for (double seconds = 1.0; seconds <= 5.0; seconds += 0.5) {
      delayChooser.addOption(seconds + " seconds", seconds);
    }
    
    // Add delay chooser to dashboard
    SmartDashboard.putData("Auto Delay", delayChooser);
  }

  /**
   * Add an auto to the auto chooser. The auto is built once here to validate that it 
   * loads (and to warm up PathPlanner's file cache), but only its NAME is stored. A 
   * fresh command is built each time autonomous starts (see getAutonomousCommand()).
   * @param displayName The name to display in the chooser
   * @param autoName The name of the auto to build (without the .auto extension)
   */
  private void addAutoToChooser(String displayName, String autoName) {
    try {
      AutoBuilder.buildAuto(autoName); // throws if the .auto or its paths are missing/invalid
      autoChooser.addOption(displayName, autoName);
    } catch (Exception ex) {
      Utils.logError("Failed to load auto " + displayName + ": " + ex.getMessage());
    }
  }

  /**
   * Use this method to define your button->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary predicate, or via the
   * named factories in {@link edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
   * {@link CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller PS4}
   * controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight joysticks}.
   */
  private void configureButtonBindings() {
    // pit-only: zero mechanisms at their current positions
    // 1. zero the turret (centered) 
    // 2. home the elevator (bottom) 
    // 3. home the climber (straight up)
    RobotModeTriggers
      .disabled()
      .and(() -> !DriverStation.isFMSAttached())
      .and(driverXbox.leftBumper())
      .and(driverXbox.rightBumper())
      .onTrue(Commands.parallel(
        // climberSubsystem.setHomePositionCommand(),
        // elevatorSubsystem.setHomePositionCommand(),
        // turretSubsystem.setHomePositionCommand()
      ));

    // toggles the drive brake mode: brake vs coast
    RobotModeTriggers.disabled().and(driverXbox.back()).onTrue(driveSubsystem.toggleBrakeModeCommand());

    // toggles the drive mode: field-relative vs robot-relative
    RobotModeTriggers.teleop().and(driverXbox.back()).onTrue(driveSubsystem.toggleFieldRelativeCommand());

    // re-zero field-relative heading only (keeps the vision/odometry position).
    // Point the robot away from the driver station first.
    RobotModeTriggers.teleop().and(driverXbox.start()).onTrue(driveSubsystem.resetHeadingCommand());

    // teleop button bindings
    RobotModeTriggers.teleop().and(driverXbox.a()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.b()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.x()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.y()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.leftTrigger())
      .onTrue(driveSubsystem.setSlowModeCommand(true))
      .onFalse(driveSubsystem.setSlowModeCommand(false));
    RobotModeTriggers.teleop().and(driverXbox.leftBumper()).onTrue(Commands.none());
    // RobotModeTriggers.teleop().and(driverXbox.rightTrigger()).whileTrue(scoring.passCommand());
    // RobotModeTriggers.teleop().and(driverXbox.rightBumper()).whileTrue(scoring.scoreCommand());
    RobotModeTriggers.teleop().and(driverXbox.povUp()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.povRight()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.povDown()).onTrue(Commands.none());
    RobotModeTriggers.teleop().and(driverXbox.povLeft()).onTrue(Commands.none());

    // SysId bindings - typically on a controller with a modifier button held
    RobotModeTriggers.test().and(driverXbox.a()).whileTrue(driveSubsystem.sysIdDriveDynamic(Direction.kForward));
    RobotModeTriggers.test().and(driverXbox.b()).whileTrue(driveSubsystem.sysIdDriveDynamic(Direction.kReverse));
    RobotModeTriggers.test().and(driverXbox.x()).whileTrue(driveSubsystem.sysIdDriveQuasistatic(Direction.kForward));
    RobotModeTriggers.test().and(driverXbox.y()).whileTrue(driveSubsystem.sysIdDriveQuasistatic(Direction.kReverse));
  }

  /**
   * Use this to configure triggers that should respond to robot/subsystem state changes.
   */
  private void configureEventTriggers() {
    // // feedback when climber is at level one climb position
    // RobotModeTriggers.teleop()
    //   .and(climberSubsystem.isAtLevelOneClimbPositionTrigger)
    //   .onTrue(feedback.infoCommand());

    // // feedback when climber is at level two climb position
    // RobotModeTriggers.teleop()
    //   .and(climberSubsystem.isAtLevelTwoClimbPositionTrigger)
    //   .onTrue(feedback.infoCommand());

    // // feedback when climber is at lower limit position
    // RobotModeTriggers.teleop()
    //   .and(climberSubsystem.isAtLowerLimitTrigger)
    //   .onTrue(feedback.warningCommand());

    // // feedback when climber is at upper limit position
    // RobotModeTriggers.teleop()
    //   .and(climberSubsystem.isAtUpperLimitTrigger)
    //   .onTrue(feedback.warningCommand());
  }

  /**
   * Use this to pass the autonomous command to the main Robot class. The selected command will 
   * be automatically scheduled on autonomous start by the main Robot class. You can add 
   * additional auto options by adding them to the auto chooser.
   * @return the command to run in autonomous, or Commands.none() to run nothing
   */
  public Command getAutonomousCommand() {
    // Read the selections (with null-safe defaults)
    Double delaySeconds = delayChooser.getSelected();
    String autoName = autoChooser.getSelected();

    // Build a FRESH auto command every time so re-enabling auto never re-composes an old instance
    Command auto = Commands.none();
    if (autoName != null && !autoName.isEmpty()) {
      try {
        auto = AutoBuilder.buildAuto(autoName);
      } catch (Exception ex) {
        Utils.logError("Failed to build auto " + autoName + ": " + ex.getMessage());
      }
    }

    // Return a command that first waits for the selected delay, then runs the auto
    return Commands.waitSeconds(delaySeconds == null ? 0.0 : delaySeconds).andThen(auto);
  }

  // -------------------------------------------------------------------------------- 
  // Match state change methods. 
  // These are called from the main Robot class when the match state changes.
  // --------------------------------------------------------------------------------

  /**
   * Initializes all subsystems for autonomous mode. Should be called from Robot.autonomousInit().
   */
  public void autonomousInit() {
    // Track state change
    wasInAuto = true;
    wasInTeleop = false;

    // Initialze subsystems
    ledSubsystem.autonomousInit();
    rumbleSubsystem.autonomousInit();
    // climberSubsystem.autonomousInit();
    driveSubsystem.autonomousInit();
    // elevatorSubsystem.autonomousInit();
    // feederSubsystem.autonomousInit();
    // flywheelSubsystem.autonomousInit();
    // intakeSubsystem.autonomousInit();
    // turretSubsystem.autonomousInit();
  }

  /**
   * Initializes all subsystems for teleop mode. Should be called from Robot.teleopInit().
   */
  public void teleopInit() {
    // Track state change
    wasInTeleop = true;

    // When testing, we sometimes enable the robot in teleop and skip autonomous.
    // If that is the case, init autonomous before initialization of teleop.
    // This doesn't call the select auto command, it just initializes the 
    // subsystems for autonomous mode.
    if (!wasInAuto) {
      ledSubsystem.autonomousInit();
      rumbleSubsystem.autonomousInit();
      // climberSubsystem.autonomousInit();
      driveSubsystem.autonomousInit();
      // elevatorSubsystem.autonomousInit();
      // feederSubsystem.autonomousInit();
      // flywheelSubsystem.autonomousInit();
      // intakeSubsystem.autonomousInit();
      // turretSubsystem.autonomousInit();
    }

    // Initialize subsystems
    ledSubsystem.teleopInit();
    rumbleSubsystem.teleopInit();
    // climberSubsystem.teleopInit();
    driveSubsystem.teleopInit();
    // elevatorSubsystem.teleopInit();
    // feederSubsystem.teleopInit();
    // flywheelSubsystem.teleopInit();
    // intakeSubsystem.teleopInit();
    // turretSubsystem.teleopInit();
  }

  /**
   * Initializes all subsystems for post match mode. Should be called from Robot.disabledInit().
   */
  public void disabledInit() {
    // Post match comes after teleop
    if (wasInTeleop) {
      // Reset state change tracking
      wasInAuto = false;
      wasInTeleop = false;

      // Clean up subsystems
      ledSubsystem.postMatch();
      rumbleSubsystem.postMatch();
      // climberSubsystem.postMatch();
      driveSubsystem.postMatch();
      // elevatorSubsystem.postMatch();
      // feederSubsystem.postMatch();
      // flywheelSubsystem.postMatch();
      // intakeSubsystem.postMatch();
      // turretSubsystem.postMatch();
    }
  }

  /**
   * This method is called periodically while the robot is disabled.
   */
  public void disabledPeriodic() {
    // Pre-match
    if (!wasInAuto && !wasInTeleop) {
      // Seed the pose heading for the current alliance (once per alliance change)
      driveSubsystem.seedHeadingForAlliance();

      // Update the starting pose guide (if enabled) to show the current robot pose and the
      // starting pose for the selected auto. This is only done in disabled mode, so the
      // drive team can position the robot on the field before the match starts.
      startingPoseGuide.update();
    }
  }
}
