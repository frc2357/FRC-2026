package first.robot.mechanisms.launcher.hood;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Rotations;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.FeedForwardConfig;
import com.revrobotics.spark.config.SignalsConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;

public final class HoodConstants {

  public static final MechanismGearing GEARING = new MechanismGearing(
    GearBox.fromStages("5:1", "9:1", "1:1", "166:20")
  );

  public static final MechanismGearing ENCODER_GEARING = new MechanismGearing(
    GearBox.fromStages("166:20")
  );

  public static final DCMotor GEARBOX = DCMotor.getNeo550(1);

  // REVLib 2027 removed encoder conversion factors, so the absolute encoder (the closed-loop
  // feedback sensor) reports raw encoder rotations: ENCODER_GEARING turns per hood rotation.
  // Every hood angle sent to or read from the Spark goes through these two conversions.

  /** Hood angle -> absolute encoder rotations (closed-loop setpoint units). */
  public static double toEncoderRotations(Angle hoodAngle) {
    return hoodAngle.in(Rotations) * ENCODER_GEARING.getMechanismToRotorRatio();
  }

  /** Absolute encoder rotations -> hood angle. */
  public static Angle fromEncoderRotations(double encoderRotations) {
    return Rotations.of(
      encoderRotations * ENCODER_GEARING.getRotorToMechanismRatio()
    );
  }

  // This is the number that should be copied from the rev hardware client when
  // pressing the "zero encoder" button
  public static final Angle PHYSICAL_ZERO_OFFSET = Rotations.of(0.320916);

  // Fabricated offset to prevent wrapping
  public static final Angle FABRICATED_ADJUSTMENT = Degrees.of(1).times(
    ENCODER_GEARING.getMechanismToRotorRatio()
  );
  public static final Angle ADJUSTED_ZERO_OFFSET = PHYSICAL_ZERO_OFFSET.minus(
    FABRICATED_ADJUSTMENT
  );

  public static final Angle LOWER_ANGLE_LIMIT = Degrees.of(0.9);
  public static final Angle UPPER_ANGLE_LIMIT = Degrees.of(34);
  public static final Angle SIM_STARTING_POSITION = Degrees.of(0.9);

  // Mass of the flywheel.
  // Telemetry name and verbosity for the arm.
  public static final String MECHANISM_NETWORK_KEY = "HoodMech";
  public static final String MOTOR_NETWORK_KEY = "HoodMotor";

  public static final Current STALL_LIMIT = Amps.of(10);

  public static final SparkBaseConfig HOOD_BASE_CONFIG = new SparkMaxConfig()
    .idleMode(IdleMode.kBrake)
    .smartCurrentLimit((int) STALL_LIMIT.in(Amps), 10)
    .voltageCompensation(12);

  public static final ClosedLoopSlot CLOSED_LOOP_SLOT = ClosedLoopSlot.kSlot0;
  // Per encoder rotation of error. robotbase's 50 (per hood rotation) rescaled by ENCODER_GEARING
  // to keep the same output per degree of hood error.
  // TODO: retune on hardware; robotbase's value was tuned while bug #4 mixed degrees and rotations.
  public static final double P = 50 / ENCODER_GEARING.getMechanismToRotorRatio();
  public static final double I = 0;
  public static final double D = 0;
  public static final double KS = 0.1;
  public static final double KV = 0.0;
  public static final double KA = 0.0;
  public static final double TOLERANCE_ENCODER_ROTATIONS = toEncoderRotations(Degrees.of(0.1));

  public static final ClosedLoopSlot SIM_CLOSED_LOOP_SLOT =
    ClosedLoopSlot.kSlot1;
  // Tuned in sim (HoodSim): settles 17 deg in ~160 ms, no overshoot. Overshoots from ~15, oscillates
  // at ~30; D only adds noise (REV sim velocity has hall-sensor noise).
  public static final double SIM_P = 10;
  public static final double SIM_I = 0;
  public static final double SIM_D = 0;
  public static final double SIM_KS = 0.0;
  public static final double SIM_KV = 0.0;
  public static final double SIM_KA = 0.0;
  public static final double SIM_TOLERANCE_ENCODER_ROTATIONS = toEncoderRotations(Degrees.of(0.01));

  public static final SimpleMotorFeedforward FEEDFORWARD =
    new SimpleMotorFeedforward(KS, KV, KA);

  public static final SparkBaseConfig MOTOR_CONFIG = new SparkMaxConfig()
    .idleMode(IdleMode.kBrake)
    .openLoopRampRate(.25)
    .voltageCompensation(12)
    .smartCurrentLimit(
      (int) STALL_LIMIT.in(Amps),
      (int) STALL_LIMIT.in(Amps)
    );

  public static final ClosedLoopConfig CLOSED_LOOP_CONFIG =
    MOTOR_CONFIG.closedLoop
      .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
      .allowedClosedLoopError(TOLERANCE_ENCODER_ROTATIONS, CLOSED_LOOP_SLOT)
      .pid(P, I, D, CLOSED_LOOP_SLOT)
      .allowedClosedLoopError(SIM_TOLERANCE_ENCODER_ROTATIONS, SIM_CLOSED_LOOP_SLOT)
      .pid(SIM_P, SIM_I, SIM_D, SIM_CLOSED_LOOP_SLOT);
  public static final FeedForwardConfig FEED_FORWARD_CONFIG =
    CLOSED_LOOP_CONFIG.feedForward
      .sva(KS, KV, KA, CLOSED_LOOP_SLOT)
      .sva(SIM_KS, SIM_KV, SIM_KA, SIM_CLOSED_LOOP_SLOT);
  // No conversion factors (removed in REVLib 2027); see toEncoderRotations/fromEncoderRotations.
  public static final EncoderConfig ENCODER_CONFIG = MOTOR_CONFIG.encoder;
  public static final AbsoluteEncoderConfig ABSOLUTE_ENCODER_CONFIG =
    MOTOR_CONFIG.absoluteEncoder;

  public static final SignalsConfig SIGNAL_CONFIG = HOOD_BASE_CONFIG.signals
    .absoluteEncoderPositionPeriodMs(20)
    .absoluteEncoderVelocityPeriodMs(20);

  public static final Dimensionless AXIS_MAX_SPEED = Percent.of(30);
  public static final Dimensionless MANUAL_HOOD_SPEED = Percent.of(10);

  public static final Distance LENGTH = Inches.of(8);
  public static final Mass MASS = Pounds.of(1.365);

  public static final Translation3d SIMULATION_STATIC_OFFSET_TRANSLATION =
    new Translation3d(Meters.of(-0.171), Meters.of(-0.072), Meters.of(0.382));

  // When fuel leaves the shooter, the exit angle is not the same as the hood angle. This offset accounts for this difference.
  // I guess-and-checked to determine this value until we were scoring. In the season, ideally this type of offset would be determined with the CAD.
  public static final Angle SIM_EXIT_ANGLE_OFFSET = Degrees.of(10);

  public static final class Setpoints {

    public static final Angle PIT_SHOT = Degrees.of(10);

    public static final Angle HOME = Degrees.of(1);

    public static final Angle HUB_SHOT = Degrees.of(1);

    public static final Angle TOWER_SHOT = Degrees.of(14);

    public static final Angle TRENCH_SHOT = Degrees.of(11);

    // Farthest corner possible
    public static final Angle OUTPOST_SHOT = Degrees.of(18);
  }

  public static final Angle PASSING_STATIC_ANGLE = Degrees.of(18); // TODO: Tune

  public static final Angle TUNING_STEP = Degrees.of(0.5);
}
