package frc.robot.shared;

import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.subsystems.drive.DriveConstants;

/**
 * Tells the setup crew, one instruction at a time, how to place the robot at the selected
 * auto's starting pose. Call update() repeatedly from disabledPeriodic().
 */
public class StartingPoseGuide {
  public enum State { NO_AUTO, NO_FIX, MOVE, IN_POSITION }

  private final Supplier<String> autoName;
  private final Supplier<Pose2d> pose;
  private final DoubleSupplier visionFixAgeSeconds;
  private final Field2d field = new Field2d();

  private String loadedAuto = null;
  private Pose2d startPose = null; // blue-origin pose from the auto file
  private String loadError = null;
  private State state = State.NO_AUTO;

  public StartingPoseGuide(
    Supplier<String> autoName, 
    Supplier<Pose2d> pose, 
    DoubleSupplier visionFixAgeSeconds
  ) {
    this.autoName = autoName;
    this.pose = pose;
    this.visionFixAgeSeconds = visionFixAgeSeconds;
    SmartDashboard.putData("Auto Align/Field", field);
  }

  /** 
   * Current state, e.g. for driving robot LEDs (green when IN_POSITION). 
   */
  public State getState() {
    return state;
  }

  /*
   * Updates the state and SmartDashboard.
   */
  public void update() {
    String name = autoName.get();
    if (name == null || name.isEmpty()) {
      show(State.NO_AUTO, "Select an auto");
      return;
    }
    if (!name.equals(loadedAuto)) {
      load(name);
    }
    if (startPose == null) {
      show(State.NO_AUTO, loadError);
      return;
    }

    Pose2d target = Utils.isRedAlliance() ? FlippingUtil.flipFieldPose(startPose) : startPose;
    Pose2d current = pose.get();
    field.setRobotPose(current);
    field.getObject("Target").setPose(target);

    // Without a recent vision fix the pose is just wherever the robot booted, so don't guess
    if (visionFixAgeSeconds.getAsDouble() > DriveConstants.kStartPoseMaxVisionAgeSeconds) {
      show(State.NO_FIX, "No vision fix: hold still with a tag in view");
      return;
    }

    // Error in the ROBOT's frame: +X = forward, +Y = left, +rotation = CCW
    Transform2d error = target.minus(current);
    double forward = error.getX();
    double left = error.getY();
    double rotate = error.getRotation().getDegrees();
    double tol = DriveConstants.kStartPoseTranslationToleranceMeters;
    double rotTol = DriveConstants.kStartPoseRotationToleranceDegrees;

    if (error.getTranslation().getNorm() < tol && Math.abs(rotate) < rotTol) {
      show(State.IN_POSITION, "IN POSITION");
      return;
    }

    // Give only the instruction for whichever axis is furthest out of tolerance
    double forwardScore = Math.abs(forward) / tol;
    double leftScore = Math.abs(left) / tol;
    double rotateScore = Math.abs(rotate) / rotTol;
    if (rotateScore >= forwardScore && rotateScore >= leftScore) {
      show(State.MOVE, String.format("Rotate %s %.0f°", rotate >= 0 ? "CCW" : "CW", Math.abs(rotate)));
    } else if (forwardScore >= leftScore) {
      show(State.MOVE, String.format("Move %s %.0f cm", forward >= 0 ? "FORWARD" : "BACK", Math.abs(forward) * 100));
    } else {
      show(State.MOVE, String.format("Move %s %.0f cm", left >= 0 ? "LEFT" : "RIGHT", Math.abs(left) * 100));
    }
  }

  /** 
   * Reads only the auto's JSON (builds no commands); runs once per selection change. 
   */
  private void load(String name) {
    loadedAuto = name;
    startPose = null;
    loadError = null;
    try {
      List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(name);
      if (!paths.isEmpty()) {
        startPose = paths.get(0).getStartingHolonomicPose().orElse(null);
      }
    } catch (Exception ex) {
      loadError = "Couldn't load \"" + name + "\"";
      return;
    }
    if (startPose == null) {
      loadError = "Auto has no starting pose";
    }
  }

  /**
   * Updates the state and SmartDashboard.
   * @param newState The new state to set.
   * @param message The message to display on SmartDashboard.
   */
  private void show(State newState, String message) {
    state = newState;
    SmartDashboard.putString("Auto Align/Status", message);
    SmartDashboard.putBoolean("Auto Align/In Position", newState == State.IN_POSITION);
  }
}
