package first.robot.mechanisms.intake.intakerunner;

import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import first.robot.constants.CanIds;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Dimensionless;

@Logged
public class IntakeRunner implements Mechanism {

  private final TalonFX m_leftMotor = new TalonFX(
    CanIds.LEFT_INTAKE_RUNNER_MOTOR,
    CanIds.MECHANISM_BUS
  );
  private final TalonFX m_rightMotor = new TalonFX(
    CanIds.RIGHT_INTAKE_RUNNER_MOTOR,
    CanIds.MECHANISM_BUS
  );
  private final IntakeRunnerSim m_sim;
  private final TelemetryTable m_telemetry = Telemetry.getTable("IntakeRunner");

  public IntakeRunner() {
    m_leftMotor.getConfigurator().apply(IntakeRunnerConstants.MOTOR_CONFIG);
    m_rightMotor.getConfigurator().apply(IntakeRunnerConstants.MOTOR_CONFIG);

    m_rightMotor.setControl(
      new Follower(CanIds.LEFT_INTAKE_RUNNER_MOTOR, MotorAlignmentValue.Opposed)
    );

    Scheduler.getDefault().addPeriodic(this::periodic);
    if (RobotBase.isSimulation()) {
      m_sim = new IntakeRunnerSim(m_leftMotor, m_rightMotor);
      Scheduler.getDefault().addPeriodic(this::simulationPeriodic);
    } else {
      m_sim = null;
    }
  }

  private void setSpeed(Dimensionless percentOutput) {
    m_leftMotor.setThrottle(percentOutput.in(Value));
  }

  private void setSpeedFromAxis(Dimensionless axis) {
    setSpeed(axis.times(IntakeRunnerConstants.AXIS_MAX_SPEED));
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotor() {
    m_leftMotor.stopMotor();
  }

  public Dimensionless getPercentOutput() {
    return Percent.of(m_leftMotor.getDutyCycle().getValueAsDouble());
  }

  /** Reads the supplier once and holds that speed until canceled, as robotbase did. */
  public Command setSpeed(Supplier<Dimensionless> speed) {
    return run(coro -> {
      setSpeed(speed.get());
      coro.park();
    })
      .whenExited(this::stopMotor)
      .named("Intake Runner: set speed");
  }

  public Command setSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Intake Runner: set speed from axis");
  }

  public Command stop() {
    return run(coro -> stopMotor()).named("Intake Runner: stop");
  }

  private void periodic() {
    m_telemetry.log(
      "motorVelocityRotationsPerMinute",
      m_leftMotor.getRotorVelocity().getValue().in(RPM)
    );
  }

  private void simulationPeriodic() {
    m_sim.update();

    m_telemetry.log("simFlywheelVelocityRotationsPerMinute", m_sim.getVelocity().in(RPM));
    m_telemetry.log("simCurrentDrawAmps", m_sim.getCurrentDrawAmps());
  }
}
