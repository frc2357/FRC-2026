package first.robot.controls;

import first.robot.Robot;
import first.robot.constants.ControllerPorts;
import first.robot.mechanisms.SuperMechanism;
import first.robot.mechanisms.intake.intakerunner.IntakeRunnerConstants;
import first.robot.mechanisms.launcher.hood.HoodConstants;
import org.wpilib.command3.button.CommandXboxController;

/** Pit testing bindings. Construct in an opmode constructor. */
public class PitControls {

  private final CommandXboxController m_controller = new CommandXboxController(
    ControllerPorts.PIT
  );

  public PitControls(Robot robot) {
    SuperMechanism superMechanism = robot.superMechanism;

    m_controller.b().whileTrue(superMechanism.shootSlowlyForPit());
    m_controller.x().onTrue(superMechanism.swerve.crossWheels());
    m_controller.a().whileTrue(superMechanism.swerve.runDriveTest());
    m_controller.y().whileTrue(superMechanism.intake.cycleForPit());
    m_controller.dpadLeft().whileTrue(superMechanism.intake.autoDeploy());
    m_controller
      .rightBumper()
      .whileTrue(
        superMechanism.intake.runner.setSpeed(() -> IntakeRunnerConstants.TELEOP_INTAKING_SPEED)
      );
    m_controller.leftBumper().whileTrue(superMechanism.clean());
    m_controller
      .dpadUp()
      .whileTrue(superMechanism.launcher.hood.setSpeed(() -> HoodConstants.MANUAL_HOOD_SPEED));
    m_controller
      .dpadDown()
      .whileTrue(
        superMechanism.launcher.hood.setSpeed(() -> HoodConstants.MANUAL_HOOD_SPEED.times(-1))
      );
  }
}
