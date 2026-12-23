package first.robot.mechanisms.intake.intakepivot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.hardware.TalonFX;
import first.robot.constants.CanIds;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Dimensionless;

@Logged
public class IntakePivot implements Mechanism {

  private final TalonFX m_motor = new TalonFX(
    CanIds.INTAKE_PIVOT_MOTOR,
    CanIds.MECHANISM_BUS
  );
  private final IntakePivotSim m_sim;
  private final TelemetryTable m_telemetry = Telemetry.getTable("IntakePivot");

  private final Current m_stallThreshold;

  // Created once so they are polled globally with a single debouncer (plan U5).
  private final Trigger m_currentStallingTrigger;
  private final Trigger m_inDeployedPositionTrigger;

  public IntakePivot() {
    m_motor.getConfigurator().apply(IntakePivotConstants.MOTOR_CONFIG);
    // The robot starts with the pivot retracted against the upper hard stop.
    m_motor.setPosition(0);

    m_stallThreshold = RobotBase.isSimulation()
      ? IntakePivotConstants.SIM_AMP_STALL_THRESHOLD
      : IntakePivotConstants.AMP_STALL_THRESHOLD;

    m_currentStallingTrigger = new Trigger(this::isIntakeCurrentStalling);
    m_inDeployedPositionTrigger = new Trigger(this::isInDeployedPosition);

    Scheduler.getDefault().addPeriodic(this::periodic);
    if (RobotBase.isSimulation()) {
      m_sim = new IntakePivotSim(m_motor);
      Scheduler.getDefault().addPeriodic(this::simulationPeriodic);
    } else {
      m_sim = null;
    }
  }

  private void setSpeed(Dimensionless speed) {
    m_motor.setThrottle(speed.in(Value));
  }

  private void setSpeedFromAxis(Dimensionless axis) {
    setSpeed(axis.times(IntakePivotConstants.AXIS_MAX_SPEED));
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotor() {
    m_motor.stopMotor();
  }

  public Angle getPosition() {
    return m_motor.getPosition().getValue();
  }

  public Current getStatorCurrent() {
    return m_motor.getStatorCurrent().getValue();
  }

  public boolean isIntakeCurrentStalling() {
    return Amps.of(getStatorCurrent().abs(Amps)).gte(m_stallThreshold);
  }

  // The encoder is zeroed at the upper hard stop and decreases toward deployed.
  public boolean isAbovePosition(Angle targetAngle) {
    return getPosition().gte(targetAngle);
  }

  public boolean isBelowPosition(Angle targetAngle) {
    return getPosition().lte(targetAngle);
  }

  public boolean isInDeployedPosition() {
    return isBelowPosition(IntakePivotConstants.INTAKE_DEPLOYED_ENCODER_ROTATIONS);
  }

  public Trigger isIntakeCurrentStallingTrigger() {
    return m_currentStallingTrigger;
  }

  public Trigger isInDeployedPositionTrigger() {
    return m_inDeployedPositionTrigger;
  }

  /** Built per call, so create it inside a command (it is then command-scoped). */
  public Trigger isAbovePositionTrigger(Angle targetAngle) {
    return new Trigger(() -> isAbovePosition(targetAngle));
  }

  /** Built per call, so create it inside a command (it is then command-scoped). */
  public Trigger isBelowPositionTrigger(Angle targetAngle) {
    return new Trigger(() -> isBelowPosition(targetAngle));
  }

  // Sim only (m_sim is null on the robot), so keep Epilogue from calling them.
  @NotLogged
  public Pose3d getIntakePivotSimPose() {
    return m_sim.getCurrentIntakePivotPose();
  }

  @NotLogged
  public Pose3d getHopperSimPose() {
    return m_sim.getHopperSimPose();
  }

  /** Reads the supplier once and holds that speed until canceled, as robotbase did. */
  public Command setSpeed(Supplier<Dimensionless> speed) {
    return run(coro -> {
      setSpeed(speed.get());
      coro.park();
    })
      .whenExited(this::stopMotor)
      .named("Intake Pivot: set speed");
  }

  public Command setSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Intake Pivot: set speed from axis");
  }

  /** Redefines the current position as fully retracted; use it if the encoder has drifted. */
  public Command zeroEncoder() {
    return Command.noRequirements(coro -> m_motor.setPosition(0)).named(
      "Intake Pivot: zero encoder"
    );
  }

  public Command stop() {
    return run(coro -> stopMotor()).named("Intake Pivot: stop");
  }

  private void periodic() {
    m_telemetry.log("appliedOutput", m_motor.getDutyCycle().getValueAsDouble());
    m_telemetry.log(
      "motorVelocityRotationsPerMinute",
      m_motor.getRotorVelocity().getValue().in(RPM)
    );
  }

  private void simulationPeriodic() {
    m_sim.update();
  }
}
