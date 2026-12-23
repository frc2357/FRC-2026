package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Time;

public final class ShiftConstants {

  public static final Time AUTO_LENGTH = Seconds.of(20);
  public static final Time TELEOP_LENGTH = Seconds.of(140);

  // Times relative to teleop (start of teleop = 0)
  public static final Time[] TELEOP_SHIFT_START_TIMES = {
    Seconds.of(0),
    Seconds.of(10.0),
    Seconds.of(35.0),
    Seconds.of(60.0),
    Seconds.of(85.0),
    Seconds.of(110.0),
  };
  public static final Time[] TELEOP_SHIFT_END_TIMES = {
    Seconds.of(10.0),
    Seconds.of(35.0),
    Seconds.of(60.0),
    Seconds.of(85.0),
    Seconds.of(110.0),
    Seconds.of(140.0),
  };

  // Order of when hub is active when we lose auto
  public static final boolean[] AUTO_LOSE_SCHEDULE = {
    true,
    true,
    false,
    true,
    false,
    true,
  };
  // Order of when hub is active when we win auto
  public static final boolean[] AUTO_WIN_SCHEDULE = {
    true,
    false,
    true,
    false,
    true,
    true,
  };
}
