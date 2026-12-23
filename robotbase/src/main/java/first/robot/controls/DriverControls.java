package first.robot.controls;

import static org.wpilib.units.Units.Value;

import first.robot.Robot;
import first.robot.ShotCalculator;
import first.robot.constants.ControllerPorts;
import first.robot.mechanisms.SuperMechanism;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Dimensionless;

/** Driver bindings. Construct in an opmode constructor so the bindings belong to that opmode. */
public class DriverControls {

  private final CommandXboxController m_controller = new CommandXboxController(
    ControllerPorts.DRIVER
  );
  private final TelemetryTable m_telemetry = Telemetry.getTable("DriverControls");

  public DriverControls(Robot robot) {
    SuperMechanism superMechanism = robot.superMechanism;
    ShotCalculator shot = robot.shotCalculator;

    Trigger isIntaking = m_controller.leftTrigger();
    Trigger isShooting = m_controller
      .rightTrigger()
      .or(m_controller.rightBumper())
      .or(m_controller.leftBumper())
      .or(m_controller.y())
      .or(m_controller.x());

    m_controller.view().onTrue(superMechanism.swerve.flipPerspective());
    m_controller.menu().onTrue(superMechanism.swerve.resetPerspective());

    isIntaking.whileTrue(superMechanism.intake.intake());

    // Shake fuel into the indexer while shooting; put the intake back down when done.
    isShooting.and(isIntaking.negate()).whileTrue(superMechanism.intake.jiggle());
    isShooting.negate().and(isIntaking.negate()).onTrue(superMechanism.intake.deploy());

    isShooting
      .and(() -> !shot.isInAllianceZone())
      .whileTrue(superMechanism.swerve.usePassDriveModifiers());
    isShooting
      .and(shot::isInAllianceZone)
      .whileTrue(superMechanism.swerve.useScoreDriveModifiers());
    isIntaking
      .and(isShooting.negate())
      .whileTrue(superMechanism.swerve.useIntakeDriveModifiers());
    isShooting
      .negate()
      .and(isIntaking.negate())
      .whileTrue(superMechanism.swerve.resetDriveModifiers());

    m_controller
      .rightTrigger()
      .whileTrue(superMechanism.teleopScore(shot, this::getLeftX, this::getLeftY, m_controller.a()));
    m_controller
      .rightTrigger()
      .whileTrue(
        Command.noRequirements(coro -> {
          m_telemetry.log("isShooting", true);
          coro.park();
        })
          .whenExited(() -> m_telemetry.log("isShooting", false))
          .named("Driver Controls: log shooting")
      );

    m_controller.rightBumper().whileTrue(superMechanism.scoreTrench());
    m_controller.y().whileTrue(superMechanism.scoreOutpost());
    m_controller.x().whileTrue(superMechanism.scoreHub());
    m_controller.leftBumper().whileTrue(superMechanism.scoreTower());
  }

  public Dimensionless getRightX() {
    return Value.of(modifyAxis(-m_controller.getRightX()));
  }

  public Dimensionless getLeftX() {
    return Value.of(modifyAxis(-m_controller.getLeftX()));
  }

  public Dimensionless getLeftY() {
    return Value.of(modifyAxis(-m_controller.getLeftY()));
  }

  private double modifyAxis(double value) {
    value = MathUtil.applyDeadband(value, ControlsConstants.DRIVER_CONTROLLER_DEADBAND);
    return Math.copySign(
      Math.pow(Math.abs(value), ControlsConstants.JOYSTICK_RAMP_EXPONENT),
      value
    );
  }

  private void setRumble(double intensity) {
    m_controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, intensity);
    m_controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, intensity);
  }

  public Command rumble() {
    return Command.noRequirements(coro -> {
      setRumble(ControlsConstants.DRIVER_RUMBLE_INTENSITY);
      coro.wait(ControlsConstants.DRIVER_RUMBLE_TIME);
    })
      .whenExited(() -> setRumble(0))
      .named("Driver Controls: rumble");
  }
}
