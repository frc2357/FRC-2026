package first.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Seconds;

import first.robot.constants.RobotConstants;
import first.robot.mechanisms.SuperMechanism;
import first.robot.mechanisms.launcher.hood.HoodConstants;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import first.robot.util.FuelSim;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Distance;

/**
 * Simulation-only game play: fuel on the field, intaking into the robot, launching when the
 * shooter is ready, hub scores, and the mechanism poses AdvantageScope draws on the robot model.
 * Robot creates it only in simulation and calls {@link #update()} every loop.
 */
public class RobotSim {

  // FuelSim's robot pose sits at the shooter, rotated 90 degrees, so its +x is the robot's left
  // and its +y is the robot's back. The intake box covers the full robot width, from the front
  // bumper to 12 inches past it.
  private static final Distance INTAKE_X_MIN = Meters.of(
    -RobotConstants.WIDTH.div(2).in(Meters) - ShooterConstants.ROBOT_TO_SHOOTER.getY()
  );
  private static final Distance INTAKE_X_MAX = Meters.of(
    RobotConstants.WIDTH.div(2).in(Meters) - ShooterConstants.ROBOT_TO_SHOOTER.getY()
  );
  private static final Distance INTAKE_Y_MIN = Meters.of(
    ShooterConstants.ROBOT_TO_SHOOTER.getX() -
    RobotConstants.LENGTH.div(2).plus(Inches.of(12)).in(Meters)
  );
  private static final Distance INTAKE_Y_MAX = Meters.of(
    ShooterConstants.ROBOT_TO_SHOOTER.getX() - RobotConstants.LENGTH.div(2).in(Meters)
  );

  private final SuperMechanism m_superMechanism;
  private final FuelSim m_fuelSim = new FuelSim();
  private final Timer m_shotTimer = new Timer();
  private final TelemetryTable m_telemetry = Telemetry.getTable("RobotSim");
  private final TunableBoolean m_resetFuel = Tunables.addBoolean("RobotSim/resetFuel", false);

  private int m_storedFuel = 0;

  public RobotSim(SuperMechanism superMechanism) {
    m_superMechanism = superMechanism;

    m_fuelSim.spawnStartingFuel();
    m_fuelSim.setSubticks(1);
    m_fuelSim.setLoggingFrequency(Hertz.of(20));
    m_fuelSim.registerRobot(
      RobotConstants.WIDTH,
      RobotConstants.LENGTH,
      RobotConstants.HEIGHT,
      this::getFuelSimPose,
      superMechanism.swerve::getCurrentFieldRelativeSpeeds
    );
    m_fuelSim.registerIntake(
      INTAKE_X_MIN,
      INTAKE_X_MAX,
      INTAKE_Y_MIN,
      INTAKE_Y_MAX,
      this::canIntake,
      () -> m_storedFuel++
    );
    m_fuelSim.start();
    m_shotTimer.start();
  }

  public void update() {
    if (m_resetFuel.get()) {
      m_fuelSim.clearFuel();
      m_fuelSim.spawnStartingFuel();
      m_resetFuel.set(false);
    }

    launchFuelIfReady();
    m_fuelSim.updateSim();

    m_telemetry.log(
      "componentPoses",
      new Pose3d[] {
        m_superMechanism.launcher.hood.getHoodSimPose(),
        m_superMechanism.intake.pivot.getIntakePivotSimPose(),
        m_superMechanism.intake.pivot.getHopperSimPose(),
      },
      Pose3d.struct
    );
    m_telemetry.log("intakeBox", getIntakeBox(), Pose2d.struct);
    m_telemetry.log("storedFuel", m_storedFuel);
    m_telemetry.log("blueHubScore", FuelSim.Hub.BLUE_HUB.getScore());
    m_telemetry.log("redHubScore", FuelSim.Hub.RED_HUB.getScore());
  }

  /**
   * Launches one stored fuel every SIM_TIME_BETWEEN_SHOTS while the feeder and shooter are at
   * speed. Uses the shooter's initial (tighter) tolerance because the sim doesn't model the
   * flywheel slowing down as fuel goes through.
   */
  private void launchFuelIfReady() {
    if (
      !RobotState.isEnabled() ||
      !m_superMechanism.indexer.feeder.isAtTargetVelocity() ||
      !m_shotTimer.hasElapsed(ShooterConstants.SIM_TIME_BETWEEN_SHOTS.in(Seconds)) ||
      !m_superMechanism.launcher.shooter.isAtInitialTargetVelocity()
    ) {
      return;
    }
    m_shotTimer.reset();

    if (m_storedFuel == 0) return;
    m_storedFuel--;

    m_fuelSim.launchFuel(
      m_superMechanism.launcher.shooter.getSimExitVelocity(),
      Degrees.of(90)
        .minus(m_superMechanism.launcher.hood.getAngle())
        .minus(HoodConstants.SIM_EXIT_ANGLE_OFFSET),
      Degrees.zero(),
      ShooterConstants.ROBOT_TO_SHOOTER_HEIGHT
    );
  }

  private boolean canIntake() {
    return (
      m_superMechanism.intake.runner.getPercentOutput().gt(Percent.of(0)) &&
      m_storedFuel < RobotConstants.MAX_FUEL_CAPACITY
    );
  }

  private Pose2d getFuelSimPose() {
    return m_superMechanism.swerve
      .getFieldRelativePose2d()
      .plus(ShooterConstants.ROBOT_TO_SHOOTER);
  }

  /** Field-relative corners of the intake box, closed into a loop for drawing. */
  private Pose2d[] getIntakeBox() {
    Pose2d origin = getFuelSimPose();
    Pose2d corner0 = getIntakeCorner(origin, INTAKE_X_MIN, INTAKE_Y_MIN);
    return new Pose2d[] {
      corner0,
      getIntakeCorner(origin, INTAKE_X_MAX, INTAKE_Y_MIN),
      getIntakeCorner(origin, INTAKE_X_MAX, INTAKE_Y_MAX),
      getIntakeCorner(origin, INTAKE_X_MIN, INTAKE_Y_MAX),
      corner0,
    };
  }

  private static Pose2d getIntakeCorner(Pose2d origin, Distance x, Distance y) {
    return origin.plus(new Transform2d(x, y, Rotation2d.ZERO));
  }
}
