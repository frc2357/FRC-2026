package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Value;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Dimensionless;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.Constants.CAN_ID;
import frc.robot.Constants.INTAKE_PIVOT;
import java.util.function.Supplier;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.remote.TalonFXWrapper;

public class IntakePivot extends SubsystemBase {

  private TalonFX m_motor;

  private SmartMotorControllerConfig m_smartMotorControllerConfig;
  // Create our SmartMotorController from our Spark and config with the NEO.
  private SmartMotorController m_sparkSmartMotorController;

  private final ArmConfig m_armConfig;
  // INTAKE_PIVOT Mechanism
  private Arm m_arm;

  public IntakePivot() {
    m_motor = new TalonFX(CAN_ID.INTAKE_PIVOT_MOTOR, CANBus.roboRIO());

    m_smartMotorControllerConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.OPEN_LOOP)
      .withIdleMode(MotorMode.BRAKE)
      // Telemetry name and verbosity level
      .withTelemetry(
        INTAKE_PIVOT.MOTOR_NETWORK_KEY,
        Constants.ROBOT.MECHANISM_VERBOSITY
      )
      // Gearing from the motor rotor to final shaft.
      .withGearing(INTAKE_PIVOT.GEARING)
      // Motor properties to prevent over currenting.
      .withStatorCurrentLimit(INTAKE_PIVOT.STALL_LIMIT);

    m_sparkSmartMotorController = new TalonFXWrapper(
      m_motor,
      DCMotor.getKrakenX60(1),
      m_smartMotorControllerConfig
    );

    m_armConfig = new ArmConfig(m_sparkSmartMotorController)
      // Diameter of the arm.
      // Mass of the arm.
      .withMass(INTAKE_PIVOT.MASS)
      .withLength(INTAKE_PIVOT.LENGTH)
      .withHardLimit(INTAKE_PIVOT.SIM_LOWER_ANGLE, INTAKE_PIVOT.SIM_UPPER_ANGLE)
      .withStartingPosition(INTAKE_PIVOT.SIM_STARTING_POSITION)
      // Telemetry name and verbosity for the arm.
      .withTelemetry(
        INTAKE_PIVOT.MECHANISM_NETWORK_KEY,
        Constants.ROBOT.MECHANISM_VERBOSITY
      );

    m_arm = new Arm(m_armConfig);
  }

  /**
   * Set the dutycycle of the intake_pivot.
   *
   * @param dutyCycle DutyCycle to set.
   * @return {@link edu.wpi.first.wpilibj2.command.Command}
   */
  private Command set(double dutyCycle) {
    return m_arm.set(dutyCycle).finallyDo(() -> this.stopMotor());
  }

  public Command setSpeed(Dimensionless speed) {
    return set(speed.in(Value));
  }

  public Current getStatorCurrent() {
    return m_sparkSmartMotorController.getStatorCurrent();
  }

  public AngularVelocity getVelocity() {
    return m_motor.getVelocity().getValue();
  }

  public Dimensionless getAppliedOutput() {
    return Value.of(m_motor.getDutyCycle().getValue());
  }

  public Command axisSpeed(Supplier<Dimensionless> axis) {
    return m_arm
      .set(() -> axis.get().times(INTAKE_PIVOT.AXIS_MAX_SPEED).in(Value))
      .finallyDo(() -> this.stopMotor());
  }

  public Command stopCommand() {
    return m_arm.set(0);
  }

  public Command zeroMotorEncoder() {
    return new InstantCommand(() -> m_motor.setPosition(0));
  }

  public void stopMotor() {
    m_arm.setDutyCycleSetpoint(0);
  }

  // A trigger to check if the pivot is stalling based on motor current
  public Trigger isIntakeCurrentStallingTrigger() {
    return new Trigger(() ->
      getStatorCurrent().gte(INTAKE_PIVOT.AMP_STALL_THRESHOLD)
    ).debounce(INTAKE_PIVOT.TIME_TO_STALL.in(Seconds));
  }

  // A trigger to check if the pivot is stalling based on motor velocity and applied output
  public Trigger isIntakeVelocityStallingTrigger() {
    return new Trigger(
      () ->
        getAppliedOutput().abs(Value) >=
          INTAKE_PIVOT.VELOCITY_STALL_MIN_APPLIED_OUTPUT.in(Value) &&
        getVelocity().abs(RotationsPerSecond) <=
        INTAKE_PIVOT.VELOCITY_STALL_THRESHOLD.in(RotationsPerSecond)
    ).debounce(INTAKE_PIVOT.TIME_TO_STALL.in(Seconds));
  }

  public Trigger isAbovePositionTrigger(Angle targetAngle) {
    return new Trigger(() -> m_motor.getPosition().getValue().gte(targetAngle));
  }

  public Trigger isBelowPositionTrigger(Angle targetAngle) {
    return new Trigger(() -> m_motor.getPosition().getValue().lte(targetAngle));
  }

  public Trigger isInDeployedPositionTrigger() {
    return isBelowPositionTrigger(
      INTAKE_PIVOT.INTAKE_DEPLOYED_ENCODER_ROTATIONS
    );
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    m_arm.updateTelemetry();
    SmartDashboard.putNumber(
      "intake pivot current",
      getStatorCurrent().in(Amps)
    );
    // SmartDashboard.putNumber(
    //   "Intake Pivot Position",
    //   m_motor.getPosition().getValue().in(Rotations)
    // );
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
    m_arm.simIterate();
  }
}
