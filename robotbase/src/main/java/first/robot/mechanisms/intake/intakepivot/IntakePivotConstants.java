package first.robot.mechanisms.intake.intakepivot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;

public final class IntakePivotConstants {

  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("9:1", "3.375:1")
  );

  public static final DCMotor GEARBOX = DCMotor.getKrakenX60(1);

  // Diameter of the arm.
  public static final Distance LENGTH = Inches.of(12.5);
  // Mass of the arm.
  public static final Mass MASS = Pounds.of(7);

  public static final MomentOfInertia MOI = KilogramSquareMeters.of(
    SingleJointedArmSim.estimateMOI(
      LENGTH.baseUnitMagnitude(),
      MASS.baseUnitMagnitude()
    )
  );

  // Telemetry name and verbosity for the arm.
  public static final String MECHANISM_NETWORK_KEY = "IntakePivotMech";
  public static final String MOTOR_NETWORK_KEY = "IntakePivotMotor";

  public static final Angle SIM_LOWER_ANGLE = Degrees.of(0);
  public static final Angle SIM_UPPER_ANGLE = Degrees.of(123.3);
  public static final Angle SIM_STARTING_POSITION = Degrees.of(0);

  public static final Current STALL_LIMIT = Amps.of(40);

  // The motor encoder is zeroed with the pivot retracted and goes negative as it deploys.
  public static final TalonFXConfiguration MOTOR_CONFIG = new TalonFXConfiguration()
    .withMotorOutput(
      new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake)
    )
    .withCurrentLimits(
      new CurrentLimitsConfigs()
        .withStatorCurrentLimit(STALL_LIMIT)
        .withStatorCurrentLimitEnable(true)
    )
    .withFeedback(
      new FeedbackConfigs().withSensorToMechanismRatio(
        GEARING.getMechanismToRotorRatio()
      )
    );

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(50);

  public static final Dimensionless HOLD_DOWN_SPEED = Percent.of(-7);

  public static final Dimensionless RETRACT_SPEED = Percent.of(30);

  public static final Dimensionless DEPLOY_SPEED = Percent.of(-30);
  public static final Dimensionless GO_DOWN_REAL_FAST = Percent.of(-50);

  public static final Dimensionless PIT_UP_SPEED = Percent.of(10);
  public static final Dimensionless JIGGLE_UP_SPEED = Percent.of(20);
  public static final Dimensionless JIGGLE_DOWN_SPEED = Percent.of(-10);

  public static final Time JIGGLE_UP_TIME = Seconds.of(0.3);
  public static final Time PIT_UP_TIME = Seconds.of(1.5);

  public static final Current AMP_STALL_THRESHOLD = Amps.of(35);
  public static final Current SIM_AMP_STALL_THRESHOLD = Amps.of(10);
  public static final Time TIME_TO_STALL = Seconds.of(0.1);

  // Zeroed at the upper hard stop; fully deployed is about -0.34 rotations.
  public static final Angle INTAKE_DEPLOYED_ENCODER_ROTATIONS = Rotations.of(
    -0.33
  );
  public static final Angle INTAKE_JIGGLE_UP_ENCODER_ROTATIONS = Rotations.of(
    -0.16
  );

  // Maximum amount of time we can stall the intake against the hardstop without ripping it off
  public static final Time INTAKE_MAXIMUM_STALL_TIME = Seconds.of(3);

  public static final Translation3d SIMULATION_STATIC_OFFSET_TRANSLATION =
    new Translation3d(
      Meters.of(0.269600),
      Meters.zero(),
      Meters.of(0.169566)
    );

  // From Constants.HOPPER (the hopper slides with the intake pivot in sim)
  public static final Distance HOPPER_TRAVEL_DISTANCE = Inches.of(12.25);
}
