package frc.robot.shared;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;

/**
 * Limits how fast a 2D vector (e.g. a velocity command) can change, as a single vector,
 * so the direction of the change is preserved. Slowing down (the command shrinking) uses a
 * separate, usually larger, rate than speeding up. Call reset() when control starts.
 */
public class SlewRateLimiter2d {
  private final double maxAccel; // units per second, used while the command magnitude grows
  private final double maxDecel; // units per second, used while the command magnitude shrinks
  private Translation2d prevVal = new Translation2d();
  private double prevTime = Timer.getFPGATimestamp();

  /**
   * @param maxAccel Max rate of change while speeding up (e.g. m/s^2)
   * @param maxDecel Max rate of change while slowing down (e.g. m/s^2)
   */
  public SlewRateLimiter2d(double maxAccel, double maxDecel) {
    this.maxAccel = maxAccel;
    this.maxDecel = maxDecel;
  }

  /**
   * Calculate the new value, given the input and the time since the last call.
   * @param input The desired value (e.g. joystick command)
   * @return The new value, limited by the slew rate
   */
  public Translation2d calculate(Translation2d input) {
    // Get the time since the last call
    double currentTime = Timer.getFPGATimestamp();

    // Clamp so a long gap between calls can't turn into one giant step
    double elapsedTime = Math.min(currentTime - prevTime, 0.1);

    // Update the previous time for the next call
    prevTime = currentTime;

    // Calculate the difference between the input and the previous value
    Translation2d delta = input.minus(prevVal);

    // Calculate the distance (magnitude) of the delta vector
    double distance = delta.getNorm();

    // Slowing down gets the faster rate, so stopping is quick
    double rate = input.getNorm() < prevVal.getNorm() ? maxDecel : maxAccel;
    double maxStep = rate * elapsedTime;

    // If the distance is within the maximum step, take the full step
    if (distance <= maxStep || distance == 0.0) {
      prevVal = input;
    } else {
      prevVal = prevVal.plus(delta.times(maxStep / distance));
    }

    return prevVal;
  }

  public void reset(Translation2d value) {
    prevVal = value;
    prevTime = Timer.getFPGATimestamp();
  }
}
