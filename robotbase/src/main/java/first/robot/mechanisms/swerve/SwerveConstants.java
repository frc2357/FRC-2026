package first.robot.mechanisms.swerve;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

public final class SwerveConstants {

  public static final Time TIME_TO_COAST = Seconds.of(3);

  public static final AngularVelocity MAX_ANGULAR_RATE = RotationsPerSecond.of(1);
  public static final LinearVelocity MAX_SPEED = TunerConstants.kSpeedAt12Volts;

  public static final AngularVelocity MAX_DRIVE_AT_ANGLE_ANGULAR_RATE =
    RadiansPerSecond.of(2);

  public static final Dimensionless AXIS_MAX_ANGULAR_RATE = Percent.of(100);
  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);

  // In units per second relative to stick input (.5 takes 4 seconds to go from -1 to 1)
  public static final double SLEW_RATE_LIMIT_PER_SECOND = 3.5;

  public static final double HEADING_CONTROLLER_P = 4.5;
  public static final double HEADING_CONTROLLER_I = 0;
  public static final double HEADING_CONTROLLER_D = 0;

  public static final Dimensionless INTAKE_TRANSLATION_MODIFIER = Percent.of(100);
  public static final Dimensionless INTAKE_ROTATION_MODIFIER = Percent.of(100);

  public static final Dimensionless SCORE_TRANSLATION_MODIFIER = Percent.of(30);
  public static final Dimensionless SCORE_ROTATION_MODIFIER = Percent.of(75);

  public static final Angle TELEOP_SHOOT_DRIVE_ANGLE_TOLERANCE = Degrees.of(15);

  public static final Dimensionless PASS_TRANSLATION_MODIFIER = Percent.of(50);
  public static final Dimensionless PASS_ROTATION_MODIFIER = Percent.of(75);

  public static final Distance SHOOTER_TUNING_DISTANCE_TOLERANCE = Inches.of(.5);

  public static final Double SHOOTER_TUNING_DRIVE_P = .1;
  public static final Double SHOOTER_TUNING_DRIVE_I = 0.0;
  public static final Double SHOOTER_TUNING_DRIVE_D = 0.0;
}
