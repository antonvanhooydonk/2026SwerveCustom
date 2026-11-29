package frc.robot.shared;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;

/**
 * A class that limits the rate of change of a 2D vector (Translation2d) to prevent 
 * sudden jumps in speed. This is useful for smoothing out joystick inputs or 
 * other control signals.
 */
public class SlewRateLimiter2d {
  private final double maxAccel; // meters per second squared
  private Translation2d prevVal;
  private double prevTime;

  public SlewRateLimiter2d(double maxAccel) {
    this.maxAccel = maxAccel;
    this.prevVal = new Translation2d();
    this.prevTime = Timer.getFPGATimestamp();
  }

  /**
   * Calculates the limited output based on the input vector and the maximum allowed acceleration.
   * @param input The desired Translation2d vector.
   * @return The new limited Translation2d vector that respects the slew rate limit.
   */
  public Translation2d calculate(Translation2d input) {
    double currentTime = Timer.getFPGATimestamp();
    double elapsedTime = currentTime - prevTime;
    prevTime = currentTime;

    // Find the vector difference between desired and current velocity
    Translation2d delta = input.minus(prevVal);
    double distance = delta.getNorm();

    // If the change is within the allowed acceleration for this loop, apply it directly
    double maxStep = maxAccel * elapsedTime;
    if (distance <= maxStep || distance == 0.0) {
      prevVal = input;
    } else {
      // Scale the delta vector down to the maximum allowed step size
      prevVal = prevVal.plus(delta.times(maxStep / distance));
    }

    return prevVal;
  }

  /**
   * Resets the limiter to a specific value.
   * @param value The Translation2d vector to reset the limiter to.
   */
  public void reset(Translation2d value) {
    prevVal = value;
    prevTime = Timer.getFPGATimestamp();
  }
}
