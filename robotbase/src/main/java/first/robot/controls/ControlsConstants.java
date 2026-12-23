package first.robot.controls;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Time;

public final class ControlsConstants {

  public static final double DRIVER_CONTROLLER_DEADBAND = 0.01;
  public static final double CODRIVER_CONTROLLER_DEADBAND = 0.025;

  public static final double DRIVER_RUMBLE_INTENSITY = .5;
  public static final double CODRIVER_RUMBLE_INTENSITY = .5;

  public static final Time DRIVER_RUMBLE_TIME = Seconds.of(2);
  public static final Time CODRIVER_RUMBLE_TIME = Seconds.of(2);

  public static final double JOYSTICK_RAMP_EXPONENT = 1;
}
