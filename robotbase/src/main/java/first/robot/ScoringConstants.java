package first.robot;

import first.robot.constants.FieldLocations;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;
import org.wpilib.units.measure.Time;

public final class ScoringConstants {

  /**
   * The latency compensation to account for the time a ball is feeding, in the shooter,
   * or signals being sent to the motors for shoot on the fly algorithm
   *
   * I do not understand why the best value for this is zero
   *  */
  public static final Time SOTF_LATENCY_COMPENSATION = Seconds.of(0);

  public static final String IS_SOTF_KEY = "Enable SOTF";

  public static final int SOTF_CONVERGE_ITERATIONS = 20;
  public static final int DRIVE_ANGLE_CONVERGE_ITERATIONS = 2;

  public static final Time TIME_TO_WARN_FOR_ACTIVE_HUB = Seconds.of(10);

  public static final Time PREFIRE_FEED_LATENCY = Seconds.of(0.5);

  public static final Rectangle2d[] NO_SHOOT_ZONES = new Rectangle2d[] {
    // This rect represents a 47in x 47in square centered on the neutral zone side of the hub.
    // Basically the hub if it were translated 47in towards the neutral zone.
    new Rectangle2d(
      FieldLocations.Hub.FAR_RIGHT_CORNER,
      FieldLocations.Hub.FAR_RIGHT_CORNER.plus(
        new Translation2d(FieldLocations.Hub.WIDTH_METERS, FieldLocations.Hub.WIDTH_METERS)
      )
    ),
  };
}
