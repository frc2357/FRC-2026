package first.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.constants.FieldLocations;
import first.robot.networktables.CurveTuner;
import first.robot.util.InterpolationUtil;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.TimeUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/**
 * Shooter velocity, hood angle and time-of-flight curves by distance to the target. Curve points
 * are saved in Preferences so tuned values survive a reboot.
 */
public class ShooterCurveManager {

  public static final class ShotPoints {

    public static final Distance HUB = Inches.of(43);
    public static final Distance POINT_2 = Inches.of(75);
    public static final Distance POINT_3 = Inches.of(100);
    public static final Distance TRENCH = Inches.of(127);
    public static final Distance POINT_5 = Inches.of(150);
    public static final Distance POINT_6 = Inches.of(175);
    public static final Distance OUTPOST_CORNER = Inches.of(205);
  }

  public static final Distance[] SHOT_POINT_ARRAY = {
    ShotPoints.HUB,
    ShotPoints.POINT_2,
    ShotPoints.POINT_3,
    ShotPoints.TRENCH,
    ShotPoints.POINT_5,
    ShotPoints.POINT_6,
    ShotPoints.OUTPOST_CORNER,
  };

  public static final class PassPoints {

    public static final Distance CLOSEST = Inches.of(200);
    public static final Distance CENTER_LINE = Inches.of(300);
    public static final Distance CEILING = Inches.of(400);
    public static final Distance FURTHEST = Meters.of(FieldLocations.FIELD_LENGTH_METERS);
  }

  private final CurveTuner<DistanceUnit, Distance, AngularVelocityUnit, AngularVelocity> m_passingShooterCurve =
    new CurveTuner<>(
      "Passing Shooter Curve",
      Inches,
      RotationsPerSecond,
      InterpolationUtil::InverseInterpolate,
      InterpolationUtil::Interpolate
    );

  private final CurveTuner<DistanceUnit, Distance, AngleUnit, Angle> m_passingHoodCurve =
    new CurveTuner<>(
      "Passing Hood Curve",
      Inches,
      Degrees,
      InterpolationUtil::InverseInterpolate,
      InterpolationUtil::Interpolate
    );

  private final CurveTuner<DistanceUnit, Distance, AngularVelocityUnit, AngularVelocity> m_scoringShooterCurve =
    new CurveTuner<>(
      "Shooter Curve",
      Inches,
      RotationsPerSecond,
      InterpolationUtil::InverseInterpolate,
      InterpolationUtil::Interpolate
    );

  private final CurveTuner<DistanceUnit, Distance, AngleUnit, Angle> m_scoringHoodCurve =
    new CurveTuner<>(
      "Hood Curve",
      Inches,
      Degrees,
      InterpolationUtil::InverseInterpolate,
      InterpolationUtil::Interpolate
    );

  private final CurveTuner<DistanceUnit, Distance, TimeUnit, Time> m_timeOfFlightCurve =
    new CurveTuner<>(
      "ToF Curve",
      Inches,
      Seconds,
      InterpolationUtil::InverseInterpolate,
      InterpolationUtil::Interpolate
    );

  // Quick adjustments on top of the scoring curves, e.g. as the flywheel wheels wear.
  private final TunableDouble m_shooterOffsetRotationsPerSecond = Tunables.addDouble(
    "ShooterCurveManager/shooterOffsetRotationsPerSecond",
    0
  );
  private final TunableDouble m_hoodOffsetDegrees = Tunables.addDouble(
    "ShooterCurveManager/hoodOffsetDegrees",
    0
  );

  public ShooterCurveManager() {
    m_passingShooterCurve.put(PassPoints.CLOSEST, RotationsPerSecond.of(47));
    m_passingShooterCurve.put(PassPoints.CENTER_LINE, RotationsPerSecond.of(57));
    m_passingShooterCurve.put(PassPoints.CEILING, RotationsPerSecond.of(70));
    m_passingShooterCurve.put(PassPoints.FURTHEST, RotationsPerSecond.of(70));

    m_passingHoodCurve.put(PassPoints.CLOSEST, Degrees.of(16));
    m_passingHoodCurve.put(PassPoints.CENTER_LINE, Degrees.of(24));
    m_passingHoodCurve.put(PassPoints.CEILING, Degrees.of(34));
    m_passingHoodCurve.put(PassPoints.FURTHEST, Degrees.of(34));

    m_scoringShooterCurve.put(ShotPoints.HUB, RotationsPerSecond.of(43));
    m_scoringShooterCurve.put(ShotPoints.POINT_2, RotationsPerSecond.of(45.5));
    m_scoringShooterCurve.put(ShotPoints.POINT_3, RotationsPerSecond.of(46));
    m_scoringShooterCurve.put(ShotPoints.TRENCH, RotationsPerSecond.of(49.5));
    m_scoringShooterCurve.put(ShotPoints.POINT_5, RotationsPerSecond.of(54.25));
    m_scoringShooterCurve.put(ShotPoints.POINT_6, RotationsPerSecond.of(56.5));
    m_scoringShooterCurve.put(ShotPoints.OUTPOST_CORNER, RotationsPerSecond.of(58));

    m_scoringHoodCurve.put(ShotPoints.HUB, Degrees.of(1));
    m_scoringHoodCurve.put(ShotPoints.POINT_2, Degrees.of(4));
    m_scoringHoodCurve.put(ShotPoints.POINT_3, Degrees.of(5.5));
    m_scoringHoodCurve.put(ShotPoints.TRENCH, Degrees.of(12));
    m_scoringHoodCurve.put(ShotPoints.POINT_5, Degrees.of(14));
    m_scoringHoodCurve.put(ShotPoints.POINT_6, Degrees.of(18));
    m_scoringHoodCurve.put(ShotPoints.OUTPOST_CORNER, Degrees.of(20));

    m_timeOfFlightCurve.put(ShotPoints.HUB, Seconds.of(0.982));
    m_timeOfFlightCurve.put(ShotPoints.POINT_2, Seconds.of(1.192));
    m_timeOfFlightCurve.put(ShotPoints.POINT_3, Seconds.of(1.186));
    m_timeOfFlightCurve.put(ShotPoints.TRENCH, Seconds.of(1.112));
    m_timeOfFlightCurve.put(ShotPoints.POINT_5, Seconds.of(1.166));
    m_timeOfFlightCurve.put(ShotPoints.POINT_6, Seconds.of(1.134));
    m_timeOfFlightCurve.put(ShotPoints.OUTPOST_CORNER, Seconds.of(1.162));

    updateCurveValues();
  }

  public AngularVelocity getScoringShooterVelocity(Distance distance) {
    return m_scoringShooterCurve
      .get(distance)
      .plus(RotationsPerSecond.of(m_shooterOffsetRotationsPerSecond.get()));
  }

  public Angle getScoringHoodAngle(Distance distance) {
    return m_scoringHoodCurve.get(distance).plus(Degrees.of(m_hoodOffsetDegrees.get()));
  }

  public AngularVelocity getPassingShooterVelocity(Distance distance) {
    return m_passingShooterCurve.get(distance);
  }

  public Angle getPassingHoodAngle(Distance distance) {
    return m_passingHoodCurve.get(distance);
  }

  public Time getTimeOfFlight(Distance distance) {
    return m_timeOfFlightCurve.get(distance);
  }

  /** Reloads every curve point from Preferences (picks up values tuned on the dashboard). */
  public void updateCurveValues() {
    m_scoringShooterCurve.updateCurveValues();
    m_scoringHoodCurve.updateCurveValues();
    m_passingShooterCurve.updateCurveValues();
    m_passingHoodCurve.updateCurveValues();
    m_timeOfFlightCurve.updateCurveValues();
  }

  public CurveTuner<DistanceUnit, Distance, AngularVelocityUnit, AngularVelocity> getScoringShooterCurve() {
    return m_scoringShooterCurve;
  }

  public CurveTuner<DistanceUnit, Distance, AngleUnit, Angle> getScoringHoodCurve() {
    return m_scoringHoodCurve;
  }
}
