package first.robot.mechanisms.indexer.feeder;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Value;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.constants.CanIds;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Dimensionless;

@Logged
public class Feeder implements Mechanism {

  private final SparkMax m_motor = new SparkMax(
    CanIds.MECHANISM_PORT,
    CanIds.FEEDER_MOTOR,
    MotorType.kBrushless
  );
  private final SparkClosedLoopController m_pidController;
  private final ClosedLoopSlot m_closedLoopSlot;
  private final FeederSim m_sim;
  private final TelemetryTable m_telemetry = Telemetry.getTable("Feeder");

  private AngularVelocity m_targetVelocity = RotationsPerSecond.of(Double.NaN);

  public Feeder() {
    m_motor.configure(
      FeederConstants.FEEDER_BASE_CONFIG,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kNoPersistParameters
    );

    m_pidController = m_motor.getClosedLoopController();

    Scheduler.getDefault().addPeriodic(this::periodic);
    if (RobotBase.isSimulation()) {
      m_sim = new FeederSim(m_motor);
      m_closedLoopSlot = FeederConstants.SIM_CLOSED_LOOP_SLOT;
      Scheduler.getDefault().addPeriodic(this::simulationPeriodic);
    } else {
      m_sim = null;
      m_closedLoopSlot = FeederConstants.CLOSED_LOOP_SLOT;
    }
  }

  private void setSpeed(Dimensionless dutyCycle) {
    m_motor.setThrottle(dutyCycle.in(Value));
  }

  private void setSpeedFromAxis(Dimensionless axis) {
    setSpeed(axis.times(FeederConstants.AXIS_MAX_SPEED));
  }

  private void setSteppedSpeedFromAxis(Dimensionless axis) {
    m_motor.setThrottle(
      Math.floor(
          axis.times(FeederConstants.AXIS_MAX_SPEED).in(Value) /
            FeederConstants.STEP_AXIS_STEP
        ) *
        FeederConstants.STEP_AXIS_STEP
    );
  }

  private void setVelocity(AngularVelocity velocity) {
    m_targetVelocity = velocity;
    m_pidController.setSetpoint(
      m_targetVelocity.in(RPM),
      ControlType.kVelocity,
      m_closedLoopSlot
    );
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotor() {
    m_motor.setThrottle(0);
  }

  public AngularVelocity getVelocity() {
    return RPM.of(m_motor.getEncoder().getVelocity().get());
  }

  public boolean isAtTargetVelocity() {
    return m_pidController.isAtSetpoint().get();
  }

  public Command setSpeed(Supplier<Dimensionless> speed) {
    return runRepeatedly(() -> setSpeed(speed.get()))
      .whenExited(this::stopMotor)
      .named("Feeder: set speed");
  }

  public Command setSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Feeder: set speed from axis");
  }

  /** Rounds the axis down to a multiple of STEP_AXIS_STEP so the speed is easy to hold steady. */
  public Command setSteppedSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSteppedSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Feeder: set stepped speed from axis");
  }

  public Command setVelocity(Supplier<AngularVelocity> velocity) {
    return runRepeatedly(() -> setVelocity(velocity.get()))
      .whenExited(this::stopMotor)
      .named("Feeder: set velocity");
  }

  public Command stop() {
    return run(coro -> stopMotor()).named("Feeder: stop");
  }

  private void periodic() {
    m_telemetry.log(
      "motorVelocityRotationsPerMinute",
      m_motor.getEncoder().getVelocity().get()
    );
  }

  private void simulationPeriodic() {
    m_sim.update();

    m_telemetry.log("simFlywheelVelocityRotationsPerMinute", m_sim.getVelocity().in(RPM));
  }
}
