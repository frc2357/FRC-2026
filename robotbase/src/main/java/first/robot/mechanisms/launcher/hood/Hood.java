package first.robot.mechanisms.launcher.hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Value;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkAbsoluteEncoder;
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
import org.wpilib.epilogue.NotLogged;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Dimensionless;

@Logged
public class Hood implements Mechanism {

  private final SparkMax m_motor = new SparkMax(
    CanIds.MECHANISM_PORT,
    CanIds.HOOD_MOTOR,
    MotorType.kBrushless
  );
  private final SparkAbsoluteEncoder m_encoder;
  private final SparkClosedLoopController m_pidController;
  private final ClosedLoopSlot m_closedLoopSlot;
  private final HoodSim m_sim;
  private final TelemetryTable m_telemetry = Telemetry.getTable("Hood");

  private Angle m_targetAngle = Degrees.of(Double.NaN);

  public Hood() {
    m_motor.configure(
      HoodConstants.MOTOR_CONFIG,
      ResetMode.kNoResetSafeParameters,
      PersistMode.kNoPersistParameters
    );

    m_pidController = m_motor.getClosedLoopController();
    m_encoder = m_motor.getAbsoluteEncoder();

    Scheduler.getDefault().addPeriodic(this::periodic);
    if (RobotBase.isSimulation()) {
      m_sim = new HoodSim(m_motor);
      m_closedLoopSlot = HoodConstants.SIM_CLOSED_LOOP_SLOT;
      Scheduler.getDefault().addPeriodic(this::simulationPeriodic);
    } else {
      m_sim = null;
      m_closedLoopSlot = HoodConstants.CLOSED_LOOP_SLOT;
    }
  }

  private void setAngle(Angle angle) {
    m_targetAngle = angle;
    m_pidController.setSetpoint(
      HoodConstants.toEncoderRotations(m_targetAngle),
      ControlType.kPosition,
      m_closedLoopSlot
    );
  }

  private void setSpeed(Dimensionless speed) {
    m_motor.setThrottle(speed.in(Value));
  }

  private void setSpeedFromAxis(Dimensionless axis) {
    setSpeed(axis.times(HoodConstants.AXIS_MAX_SPEED));
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotor() {
    m_motor.stopMotor();
  }

  public Angle getAngle() {
    return HoodConstants.fromEncoderRotations(m_encoder.getPosition().get());
  }

  // Sim only (m_sim is null on the robot), so keep Epilogue from calling it.
  @NotLogged
  public Pose3d getHoodSimPose() {
    return m_sim.getPose();
  }

  public Command setAngle(Supplier<Angle> angle) {
    return runRepeatedly(() -> setAngle(angle.get()))
      .whenExited(this::stopMotor)
      .named("Hood: set angle");
  }

  /** Holds the home angle and leaves the motor holding it on exit, as robotbase did. */
  public Command home() {
    return run(coro -> {
      setAngle(HoodConstants.Setpoints.HOME);
      coro.park();
    }).named("Hood: home");
  }

  public Command setSpeed(Supplier<Dimensionless> speed) {
    return runRepeatedly(() -> setSpeed(speed.get()))
      .whenExited(this::stopMotor)
      .named("Hood: set speed");
  }

  public Command setSpeedFromAxis(Supplier<Dimensionless> axis) {
    return runRepeatedly(() -> setSpeedFromAxis(axis.get()))
      .whenExited(this::stopMotor)
      .named("Hood: set speed from axis");
  }

  public Command stop() {
    return run(coro -> stopMotor()).named("Hood: stop");
  }

  private void periodic() {
    m_telemetry.log("appliedOutput", m_motor.getAppliedOutput().get());
    m_telemetry.log("encoderVelocityRotationsPerMinute", m_encoder.getVelocity().get());
    m_telemetry.log("encoderRotations", m_encoder.getPosition().get());
  }

  private void simulationPeriodic() {
    m_sim.update();

    m_telemetry.log("simAngleDegrees", m_sim.getAngle().in(Degrees));
  }
}
