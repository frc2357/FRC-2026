package first.robot.mechanisms.swerve;

import static org.wpilib.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Publishes the swerve drive state. Register with {@code swerve.registerTelemetry(...)}; Phoenix
 * calls it from its odometry thread, so it can't rely on Epilogue.
 */
public class SwerveTelemetry {

  private static final int MODULE_COUNT = 4;

  private final LinearVelocity m_maxSpeed;
  private final TelemetryTable m_telemetry = Telemetry.getTable("Swerve");
  private final Field2d m_field = new Field2d();

  private final Mechanism2d[] m_moduleMechanisms = new Mechanism2d[MODULE_COUNT];
  // Length shows speed, angle shows direction.
  private final MechanismLigament2d[] m_moduleSpeeds = new MechanismLigament2d[MODULE_COUNT];
  // Constant length, so the direction is visible even when stopped.
  private final MechanismLigament2d[] m_moduleDirections =
    new MechanismLigament2d[MODULE_COUNT];

  /** @param maxSpeed the speed the module visualizations are scaled against */
  public SwerveTelemetry(LinearVelocity maxSpeed) {
    m_maxSpeed = maxSpeed;
    for (int i = 0; i < MODULE_COUNT; ++i) {
      m_moduleMechanisms[i] = new Mechanism2d(1, 1);
      m_moduleSpeeds[i] = m_moduleMechanisms[i]
        .getRoot("RootSpeed", 0.5, 0.5)
        .append(new MechanismLigament2d("Speed", 0.5, 0));
      m_moduleDirections[i] = m_moduleMechanisms[i]
        .getRoot("RootDirection", 0.5, 0.5)
        .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE)));
    }
  }

  public void telemeterize(SwerveDriveState state) {
    m_telemetry.log("pose", state.Pose);
    m_telemetry.log("velocity", state.Velocity);
    m_telemetry.log("moduleVelocities", state.ModuleVelocities);
    m_telemetry.log("moduleTargets", state.ModuleTargets);
    m_telemetry.log("modulePositions", state.ModulePositions);
    m_telemetry.log("timestampSeconds", state.Timestamp);
    m_telemetry.log("odometryFrequencyHertz", 1.0 / state.OdometryPeriod);

    m_field.setRobotPose(state.Pose);
    m_telemetry.log("field", m_field);

    double maxSpeedMetersPerSecond = m_maxSpeed.in(MetersPerSecond);
    for (int i = 0; i < MODULE_COUNT; ++i) {
      var module = state.ModuleVelocities[i];
      m_moduleSpeeds[i].setAngle(module.angle);
      m_moduleDirections[i].setAngle(module.angle);
      m_moduleSpeeds[i].setLength(module.velocity / (2 * maxSpeedMetersPerSecond));
      m_telemetry.log("module" + i, m_moduleMechanisms[i]);
    }
  }
}
