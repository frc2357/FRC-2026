package first.robot.mechanisms.indexer.feeder;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.FeedForwardConfig;
import com.revrobotics.spark.config.MAXMotionConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;

public final class FeederConstants {

  public static final double STEP_AXIS_STEP = 0.10;
  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);

  public static final Current STALL_LIMIT = Amps.of(40);

  public static final boolean INVERTED = true;

  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("36:18")
  );

  public static final DCMotor GEARBOX = DCMotor.getNEO(1);
  public static final MomentOfInertia MOI = KilogramSquareMeters.of(0.001);

  // Diameter of the flywheel.
  public static final Distance DIAMETER = Inches.of(2);
  // Mass of the flywheel.
  public static final Mass MASS = Pounds.of(1);
  // Maximum speed of the shooter.

  public static final String MECHANISM_NETWORK_KEY = "FeederMech";
  public static final String MOTOR_NETWORK_KEY = "FeederMotor";

  // TODO: PID, Feedforward, max angular acceleration still need tuned for mechanism
  public static final ClosedLoopSlot CLOSED_LOOP_SLOT = ClosedLoopSlot.kSlot0;
  public static final double P = 0.005;
  public static final double I = 0;
  public static final double D = 0;
  public static final double KS = 0;
  public static final double KV = 0;
  public static final double KA = 0;
  public static final AngularVelocity MAX_ANGULAR_VELOCITY = RPM.of(5676);
  public static final AngularAcceleration MAX_ANGULAR_ACCELERATION =
    RotationsPerSecondPerSecond.of(150);
  public static final AngularVelocity TOLERANCE = RPM.of(50);

  public static final ClosedLoopSlot SIM_CLOSED_LOOP_SLOT =
    ClosedLoopSlot.kSlot1;
  public static final double SIM_P = 0.005;
  public static final double SIM_I = 0;
  public static final double SIM_D = 0;
  public static final double SIM_KS = 0;
  public static final double SIM_KV = 0;
  public static final double SIM_KA = 0;
  public static final AngularVelocity SIM_MAX_ANGULAR_VELOCITY = RPM.of(5676);
  public static final AngularAcceleration SIM_MAX_ANGULAR_ACCELERATION =
    RotationsPerSecondPerSecond.of(150);
  public static final AngularVelocity SIM_TOLERANCE = RPM.of(150);

  public static final SparkBaseConfig FEEDER_BASE_CONFIG =
    new SparkMaxConfig()
      .idleMode(IdleMode.kCoast)
      .inverted(INVERTED)
      .smartCurrentLimit((int) STALL_LIMIT.in(Amps), 10)
      .openLoopRampRate(0.25)
      .voltageCompensation(12);

  public static final EncoderConfig ENCODER_CONFIG =
    FEEDER_BASE_CONFIG.encoder.quadratureAverageDepth(8);

  public static final ClosedLoopConfig CLOSED_LOOP_CONFIG =
    FEEDER_BASE_CONFIG.closedLoop
      .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      .pid(P, I, D, CLOSED_LOOP_SLOT)
      .maxOutput(MAX_ANGULAR_VELOCITY.in(RPM), CLOSED_LOOP_SLOT)
      .allowedClosedLoopError(TOLERANCE.in(RPM), CLOSED_LOOP_SLOT)
      .pid(SIM_P, SIM_I, SIM_D, SIM_CLOSED_LOOP_SLOT)
      .maxOutput(SIM_MAX_ANGULAR_VELOCITY.in(RPM), SIM_CLOSED_LOOP_SLOT)
      .allowedClosedLoopError(SIM_TOLERANCE.in(RPM), SIM_CLOSED_LOOP_SLOT);

  public static final FeedForwardConfig FEEDFORWARD_CONFIG =
    CLOSED_LOOP_CONFIG.feedForward
      .sva(KS, KV, KA, CLOSED_LOOP_SLOT)
      .sva(SIM_KS, SIM_KV, SIM_KA, SIM_CLOSED_LOOP_SLOT);

  public static final MAXMotionConfig MAX_MOTION_CONFIG =
    CLOSED_LOOP_CONFIG.maxMotion
      .maxAcceleration(
        MAX_ANGULAR_ACCELERATION.in(RotationsPerSecondPerSecond),
        CLOSED_LOOP_SLOT
      )
      .maxAcceleration(
        SIM_MAX_ANGULAR_ACCELERATION.in(RotationsPerSecondPerSecond),
        SIM_CLOSED_LOOP_SLOT
      );

  public static final Dimensionless FEED_SPEED_PERCENT = Percent.of(100);
  public static final Dimensionless REVERSE_FEED_SPEED_PERCENT = Percent.of(
    -100
  );

  public static final AngularVelocity FEED_SPEED = RotationsPerSecond.of(
    62.96576
  );
  public static final Dimensionless SLOW_FEED_SPEED = Percent.of(10);
}
