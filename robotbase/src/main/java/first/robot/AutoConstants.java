package first.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/** Setpoints used by autonomous routines. CHOREO PIDs are parked until v3 ChoreoLib (plan §7). */
public final class AutoConstants {

  public static final AngularVelocity AUTO_PASSING_SHOOTER_VELOCITY =
    RotationsPerSecond.of(40);
  public static final Angle AUTO_PASSING_HOOD_ANGLE = Degrees.of(15);

  public static final AngularVelocity AUTO_SHOOTER_IDLE =
    RotationsPerSecond.of(47);
}
