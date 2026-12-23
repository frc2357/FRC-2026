package first.robot.mechanisms.intake.intakerunner;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.MomentOfInertia;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;

public final class IntakeRunnerConstants {

  public static final TalonFXConfiguration MOTOR_CONFIG = new TalonFXConfiguration()
    .withMotorOutput(
      new MotorOutputConfigs()
        .withInverted(InvertedValue.CounterClockwise_Positive)
        .withNeutralMode(NeutralModeValue.Coast)
    )
    .withOpenLoopRamps(
      new OpenLoopRampsConfigs().withDutyCycleOpenLoopRampPeriod(
        Seconds.of(.25)
      )
    )
    .withCurrentLimits(
      new CurrentLimitsConfigs()
        .withStatorCurrentLimit(Amps.of(40))
        .withStatorCurrentLimitEnable(true)
    );

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(75);
  public static final Dimensionless TELEOP_INTAKING_SPEED = Percent.of(90);
  public static final Dimensionless CLEAN_SPEED = Percent.of(10);
  public static final Dimensionless INTAKE_JIGGLING_SPEED = Percent.of(40);

  public static final MomentOfInertia MOI = KilogramSquareMeters.of(0.00005);
  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("14:28")
  );
  public static final DCMotor GEARBOX = DCMotor.getKrakenX60(2);
}
