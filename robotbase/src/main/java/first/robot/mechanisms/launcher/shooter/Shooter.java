package first.robot.mechanisms.launcher.shooter;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import first.robot.constants.CanIds;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.LinearVelocity;

@Logged
public class Shooter implements Mechanism {

  private final TalonFX m_leftMotor = new TalonFX(
    CanIds.LEFT_SHOOTER_MOTOR,
    CanIds.MECHANISM_BUS
  );
  private final TalonFX m_rightMotor = new TalonFX(
    CanIds.RIGHT_SHOOTER_MOTOR,
    CanIds.MECHANISM_BUS
  );
  private final MotionMagicVelocityVoltage m_velocityRequest =
    new MotionMagicVelocityVoltage(0);
  private final ShooterSim m_sim;
  private final TelemetryTable m_telemetry = Telemetry.getTable("Shooter");

  private AngularVelocity m_targetVelocity = RotationsPerSecond.of(Double.NaN);

  public Shooter() {
    m_leftMotor.getConfigurator().apply(ShooterConstants.MOTOR_CONFIG);
    m_rightMotor.getConfigurator().apply(ShooterConstants.MOTOR_CONFIG);

    m_rightMotor.setControl(
      new Follower(CanIds.LEFT_SHOOTER_MOTOR, MotorAlignmentValue.Opposed)
    );

    Scheduler.getDefault().addPeriodic(this::periodic);
    if (RobotBase.isSimulation()) {
      m_sim = new ShooterSim(m_leftMotor, m_rightMotor);
      Scheduler.getDefault().addPeriodic(this::simulationPeriodic);
    } else {
      m_sim = null;
    }
  }

  private void setVelocity(AngularVelocity velocity) {
    m_targetVelocity = velocity;
    m_leftMotor.setControl(m_velocityRequest.withVelocity(velocity));
  }

  private void setSpeed(Dimensionless speed) {
    m_leftMotor.setThrottle(speed.in(Value));
  }

  private void setSpeedFromAxis(Dimensionless axis) {
    setSpeed(axis.times(ShooterConstants.AXIS_MAX_SPEED));
  }

  private void setSteppedSpeedFromAxis(Dimensionless axis) {
    m_leftMotor.setThrottle(
      Math.floor(
          axis.times(ShooterConstants.AXIS_MAX_SPEED).in(Value) /
            ShooterConstants.STEP_AXIS_STEP
        ) *
        ShooterConstants.STEP_AXIS_STEP
    );
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotor() {
    m_leftMotor.stopMotor();
  }

  public AngularVelocity getVelocity() {
    return m_leftMotor.getVelocity().getValue();
  }

  public boolean isAtInitialTargetVelocity() {
    return getVelocity().isNear(
      m_targetVelocity,
      ShooterConstants.INITIAL_SCORE_TOLERANCE
    );
  }

  public boolean isAtContinuousTargetVelocity() {
    return getVelocity().isNear(
      m_targetVelocity,
      ShooterConstants.CONTINUOUS_SCORE_TOLERANCE.in(Value)
    );
  }

  // Sim only (m_sim is null on the robot), so keep Epilogue from calling it.
  @NotLogged
  public LinearVelocity getSimExitVelocity() {
    return m_sim.getExitVelocity();
  }

  // Built per call instead of cached (exception to plan U5): callers wait on these right after
  // changing the target, and a cached debounced Trigger would still be true from the previous
  // target, so the wait would pass before the shooter spun up. Create them inside a command.

  public Trigger isAtInitialTargetVelocityTrigger() {
    return new Trigger(this::isAtInitialTargetVelocity).debounce(
      ShooterConstants.STABLE_VELOCITY,
      DebounceType.RISING
    );
  }

  public Trigger isAtContinuousTargetVelocityTrigger() {
    return new Trigger(this::isAtContinuousTargetVelocity).debounce(
      ShooterConstants.STABLE_VELOCITY,
      DebounceType.RISING
    );
  }

  public Command setVelocity(Supplier<AngularVelocity> velocity) {
    return runRepeatedly(() -> setVelocity(velocity.get()))
      .whenExited(this::stopMotor)
      .named("Shooter: set velocity");
  }

  /** Like {@link #setVelocity} but leaves the shooter spinning on exit (used between auto shots). */
  public Command setVelocityAndKeepRunning(Supplier<AngularVelocity> velocity) {
    return runRepeatedly(() -> setVelocity(velocity.get())).named(
      "Shooter: set velocity and keep running"
    );
  }

  public Command setSpeed(Supplier<Dimensionless> speed) {
    return runRepeatedly(() -> setSpeed(speed.get()))
      .whenExited(this::stopMotor)
      .named("Shooter: set speed");
  }

  public Command setSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Shooter: set speed from axis");
  }

  /** Rounds the axis down to a multiple of STEP_AXIS_STEP so the speed is easy to hold steady. */
  public Command setSteppedSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSteppedSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Shooter: set stepped speed from axis");
  }

  public Command stop() {
    return run(coro -> stopMotor()).named("Shooter: stop");
  }

  private void periodic() {
    m_telemetry.log(
      "rightMotorVelocityRotationsPerMinute",
      m_rightMotor.getVelocity().getValue().in(RPM)
    );
  }

  private void simulationPeriodic() {
    m_sim.update();

    m_telemetry.log("simFlywheelVelocityRotationsPerMinute", m_sim.getVelocity().in(RPM));
  }
}
