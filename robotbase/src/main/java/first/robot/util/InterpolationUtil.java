package first.robot.util;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.interpolation.Interpolator;
import org.wpilib.math.interpolation.InverseInterpolator;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

public class InterpolationUtil {

  public static double InverseInterpolate(
    Distance startValue,
    Distance endValue,
    Distance q
  ) {
    return InverseInterpolator.forDouble().inverseInterpolate(
      startValue.in(Inches),
      endValue.in(Inches),
      q.in(Inches)
    );
  }

  public static Angle Interpolate(Angle startValue, Angle endValue, double q) {
    return Degrees.of(
      Interpolator.forDouble().interpolate(
        startValue.in(Degrees),
        endValue.in(Degrees),
        q
      )
    );
  }

  public static AngularVelocity Interpolate(
    AngularVelocity startValue,
    AngularVelocity endValue,
    double q
  ) {
    return RPM.of(
      Interpolator.forDouble().interpolate(
        startValue.in(RPM),
        endValue.in(RPM),
        q
      )
    );
  }

  public static Time Interpolate(Time startValue, Time endValue, double q) {
    return Seconds.of(
      Interpolator.forDouble().interpolate(
        startValue.in(Seconds),
        endValue.in(Seconds),
        q
      )
    );
  }
}
