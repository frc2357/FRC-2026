package first.robot.mechanisms.indexer.kicker;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Percent;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.MomentOfInertia;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;

public final class KickerConstants {

  public static final SparkBaseConfig KICKER_CONFIG = new SparkMaxConfig()
    .idleMode(IdleMode.kCoast)
    .inverted(true)
    .smartCurrentLimit(40, 10)
    .openLoopRampRate(0.25)
    .voltageCompensation(12);

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);
  public static final Dimensionless CLEAN_SPEED = Percent.of(10);
  public static final Dimensionless KICK_SPEED = Percent.of(100);
  public static final Dimensionless REVERSE_KICK_SPEED = Percent.of(-100);

  public static final MomentOfInertia MOI = KilogramSquareMeters.of(
    0.000033609
  );
  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("9:1")
  );
  public static final DCMotor GEARBOX = DCMotor.getNeo550(1);
}
