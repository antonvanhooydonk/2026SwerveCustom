// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.shared;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

import frc.robot.shared.Elastic.Notification;
import frc.robot.shared.Elastic.NotificationLevel;

public final class Utils {
  // Prevent instantiation
  private Utils() {}

  private static final double kRepeatSuppressSeconds = 3.0;
  private static final java.util.Map<String, Double> lastSent = new java.util.HashMap<>();

  /** True if this exact message hasn't been sent recently. */
  private static boolean shouldSend(String msg) {
    double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
    Double last = lastSent.get(msg);
    if (last != null && now - last < kRepeatSuppressSeconds) {
      return false;
    }
    if (lastSent.size() > 100) {
      lastSent.clear(); // messages with changing numbers would otherwise grow the map forever
    }
    lastSent.put(msg, now);
    return true;
  }

  /** Logs a message to the console. */
  public static void logInfo(String msg) {
    System.out.println(msg);
  }

  /** Logs a warning message to the console and Driver Station. */
  public static void logWarning(String msg) {
    if (!shouldSend(msg)) return;
    DriverStation.reportWarning(msg, false);   // also prints to the console and DS log
    Elastic.sendNotification(new Notification(NotificationLevel.WARNING, "Warning", msg));
  }

  /** Logs an error message to the console and Driver Station. */
  public static void logError(String msg) {
    if (!shouldSend(msg)) return;
    DriverStation.reportError(msg, false);
    Elastic.sendNotification(new Notification(NotificationLevel.ERROR, "Error", msg));
  }

  /** For catch blocks: includes the exception and its real stack trace. */
  public static void logError(String msg, Throwable t) {
    if (!shouldSend(msg)) return;
    DriverStation.reportError(msg + ": " + t, t.getStackTrace());
    Elastic.sendNotification(new Notification(NotificationLevel.ERROR, "Error", msg));
  }

  /**
   * Determine if the robot is currently on the red alliance.
   * @return True if the robot is on the red alliance, false otherwise.
   */
  public static boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
  }

  /**
   * Normalizes an angle to the range (-π, π)
   * @param angleRadians Angle in radians
   * @return Normalized angle in radians
   */
  public static double normalizeAngleRadians(double angleRadians) {
    return MathUtil.angleModulus(angleRadians);
  }

  /**
   * Normalizes an angle to the range (-180°, 180°)
   * @param angleDegrees Angle in degrees
   * @return Normalized angle in degrees
   */
  public static double normalizeAngleDegrees(double angleDegrees) {
    return MathUtil.inputModulus(angleDegrees, -180.0, 180.0);
  }

  /**
   * Rounds a double value to 4 decimal places for display in telemetry dashboards.
   * Do not use for precise calculations internally!
   * @param value The double value to format.
   * @return The double value formatted to 4 decimal places.
   */
  public static double showDouble(double value) {
    return Math.round(value * 10000.0) / 10000.0;
  }
}
