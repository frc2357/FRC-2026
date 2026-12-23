package first.robot.mechanisms.indexer.floor;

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

public final class FloorConstants {

  public static final SparkBaseConfig MOTOR_CONFIG = new SparkMaxConfig()
    .idleMode(IdleMode.kCoast)
    .inverted(true)
    .smartCurrentLimit(40, 20)
    .openLoopRampRate(0.25)
    .voltageCompensation(12);

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);
  public static final Dimensionless SLOW_FLOOR_SPEED = Percent.of(10);
  public static final Dimensionless FLOOR_SPEED = Percent.of(80);

  public static final MomentOfInertia MOI = KilogramSquareMeters.of(
    0.000138272236
  );
  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("32:14")
  );
  public static final DCMotor GEARBOX = DCMotor.getNEO(1);
}
