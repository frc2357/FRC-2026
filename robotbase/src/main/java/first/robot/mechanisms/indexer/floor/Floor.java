package first.robot.mechanisms.indexer.floor;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Value;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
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
import org.wpilib.units.measure.Dimensionless;

@Logged
public class Floor implements Mechanism {

  private final SparkMax m_motor = new SparkMax(
    CanIds.MECHANISM_PORT,
    CanIds.FLOOR_MOTOR,
    MotorType.kBrushless
  );
  private final FloorSim m_sim;
  private final TelemetryTable m_telemetry = Telemetry.getTable("Floor");

  public Floor() {
    m_motor.configure(
      FloorConstants.MOTOR_CONFIG,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kNoPersistParameters
    );

    Scheduler.getDefault().addPeriodic(this::periodic);
    if (RobotBase.isSimulation()) {
      m_sim = new FloorSim(m_motor);
      Scheduler.getDefault().addPeriodic(this::simulationPeriodic);
    } else {
      m_sim = null;
    }
  }

  private void setSpeed(Dimensionless percentOutput) {
    m_motor.setThrottle(percentOutput.in(Value));
  }

  private void setSpeedFromAxis(Dimensionless axis) {
    setSpeed(axis.times(FloorConstants.AXIS_MAX_SPEED));
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotor() {
    m_motor.stopMotor();
  }

  public Command setSpeed(Supplier<Dimensionless> speed) {
    return runRepeatedly(() -> setSpeed(speed.get()))
      .whenExited(this::stopMotor)
      .named("Floor: set speed");
  }

  public Command setSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Floor: set speed from axis");
  }

  public Command stop() {
    return run(coro -> stopMotor()).named("Floor: stop");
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
    m_telemetry.log("simCurrentDrawAmps", m_sim.getCurrentDrawAmps());
  }
}
