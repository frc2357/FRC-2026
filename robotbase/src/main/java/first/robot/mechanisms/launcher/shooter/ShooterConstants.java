package first.robot.mechanisms.launcher.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;

public final class ShooterConstants {

  public static final double SIM_FUEL_PER_SECOND = 8;
  public static final Time SIM_TIME_BETWEEN_SHOTS = Seconds.of(1 / SIM_FUEL_PER_SECOND);

  // Flywheel linear velocity does not fully transfer to the fuel. ReCalc accounts for this in their Flywheel calculator.
  // This value was calculated by dividing the flywheel linear velocity by the exit velocity from ReCalc.
  public static final double SIM_SPEED_TRANSFER_FACTOR = 0.467;

  public static final double STEP_AXIS_STEP = 0.1;

  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("1:1")
  );

  public static final DCMotor GEARBOX = DCMotor.getKrakenX60(2);

  public static final MomentOfInertia MOI = KilogramSquareMeters.of(
    0.00290152313
  );

  // Diameter of the flywheel.
  public static final Distance DIAMETER = Inches.of(4);
  // Mass of the flywheel.
  public static final Mass MASS = Pounds.of(2.717);
  // Maximum speed of the shooter.

  public static final String MECHANISM_NETWORK_KEY = "ShooterMech";
  public static final String MOTOR_NETWORK_KEY = "ShooterMotor";

  public static final Current STALL_LIMIT = Amps.of(40);

  public static final double P = 0.08;
  public static final double I = 0;
  public static final double D = 0;
  public static final double KS = 0.18;
  public static final double KV = 0.113;
  public static final double KA = 0.01;
  public static final AngularVelocity MAX_ANGULAR_VELOCITY = RPM.of(5800);
  public static final AngularAcceleration MAX_ANGULAR_ACCELERATION =
    RotationsPerSecondPerSecond.of(150);

  // The sim model has no friction, so the same gains work in sim and on the robot.
  public static final TalonFXConfiguration MOTOR_CONFIG = new TalonFXConfiguration()
    .withMotorOutput(
      new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast)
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
    )
    .withSlot0(
      new Slot0Configs()
        .withKP(P)
        .withKI(I)
        .withKD(D)
        .withKS(KS)
        .withKV(KV)
        .withKA(KA)
        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign)
    )
    .withMotionMagic(
      new MotionMagicConfigs().withMotionMagicAcceleration(
        MAX_ANGULAR_ACCELERATION
      )
    );

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);
  public static final Dimensionless CLEAN_SPEED = Percent.of(10);
  public static final AngularVelocity INITIAL_SCORE_TOLERANCE =
    RotationsPerSecond.of(1);
  public static final Dimensionless CONTINUOUS_SCORE_TOLERANCE = Percent.of(
    10
  );
  public static final Time STABLE_VELOCITY = Seconds.of(0.1);

  public static final Transform2d ROBOT_TO_SHOOTER = new Transform2d(
    Inches.of(-6.781),
    Inches.of(-2.833),
    new Rotation2d(Degrees.of(90))
  );
  // Not exact. For some reason using 15.0375 causes the fuel to exit from several locations relative to the robot.
  public static final Distance ROBOT_TO_SHOOTER_HEIGHT = Inches.of(16);

  public static final class Setpoints {

    public static final AngularVelocity PIT_SHOT = RotationsPerSecond.of(15);

    public static final AngularVelocity HUB_SHOT = RotationsPerSecond.of(43);

    public static final AngularVelocity TOWER_SHOT = RotationsPerSecond.of(
      51
    );

    public static final AngularVelocity TRENCH_SHOT = RotationsPerSecond.of(
      49
    );

    // Farthest corner possible
    public static final AngularVelocity OUTPOST_SHOT = RotationsPerSecond.of(
      58
    );

    public static final AngularVelocity IDLE_SPEED = RotationsPerSecond.of(
      43
    );

    // Co-driver manual shot.
    public static final AngularVelocity MANUAL_VELOCITY = RPM.of(4000);
  }

  public static final AngularVelocity TUNING_STEP = RotationsPerSecond.of(
    0.5
  );

  public static final Time CURVE_UPDATE_INTERVAL = Seconds.of(0.5);
}
