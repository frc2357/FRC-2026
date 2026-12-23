package first.robot.mechanisms.indexer.tunnel;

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

public final class TunnelConstants {

  public static final SparkBaseConfig MOTOR_CONFIG = new SparkMaxConfig()
    .idleMode(IdleMode.kCoast)
    .inverted(true)
    .openLoopRampRate(0.25)
    .smartCurrentLimit(30, 20)
    .voltageCompensation(12);

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);
  public static final Dimensionless TUNNEL_SPEED = Percent.of(92.07);
  public static final Dimensionless SLOW_TUNNEL_SPEED = Percent.of(10);
  public static final Dimensionless REVERSE_TUNNEL_SPEED = Percent.of(-92.07);

  public static final MomentOfInertia MOI = KilogramSquareMeters.of(
    0.00000226503092
  );
  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("28:14", "28:16", "18:19")
  );
  public static final DCMotor GEARBOX = DCMotor.getNEO(1);
}
