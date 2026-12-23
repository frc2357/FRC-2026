package first.robot.controls;

import static org.wpilib.units.Units.Value;

import first.robot.Robot;
import first.robot.constants.ControllerPorts;
import first.robot.mechanisms.SuperMechanism;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;

/**
 * Co-driver manual controls. Hold one d-pad direction to pick what the sticks and triggers drive:
 * up = launcher, left = intake, right = floor and kicker. Construct in an opmode constructor.
 */
public class CoDriverControls {

  private final CommandXboxController m_controller = new CommandXboxController(
    ControllerPorts.CODRIVER
  );

  public CoDriverControls(Robot robot) {
    SuperMechanism superMechanism = robot.superMechanism;

    Trigger onlyLeft = m_controller
      .dpadUp()
      .negate()
      .and(m_controller.dpadRight().negate())
      .and(m_controller.dpadLeft())
      .and(m_controller.dpadDown().negate());
    Trigger onlyRight = m_controller
      .dpadUp()
      .negate()
      .and(m_controller.dpadRight())
      .and(m_controller.dpadLeft().negate())
      .and(m_controller.dpadDown().negate());
    Trigger onlyUp = m_controller
      .dpadUp()
      .and(m_controller.dpadRight().negate())
      .and(m_controller.dpadLeft().negate())
      .and(m_controller.dpadDown().negate());
    Trigger noLetterButtons = m_controller
      .a()
      .negate()
      .and(m_controller.b().negate())
      .and(m_controller.x().negate())
      .and(m_controller.y().negate());
    Trigger rightTriggerPressed = new Trigger(
      () -> m_controller.getRightTrigger() > ControlsConstants.CODRIVER_CONTROLLER_DEADBAND
    );
    Trigger leftTriggerPressed = new Trigger(
      () -> m_controller.getLeftTrigger() > ControlsConstants.CODRIVER_CONTROLLER_DEADBAND
    );

    m_controller.menu().onTrue(superMechanism.stopAll());

    // Launcher
    onlyUp
      .and(rightTriggerPressed)
      .whileTrue(
        superMechanism.launcher.shooter.setSteppedSpeedFromAxis(() ->
          Value.of(m_controller.getRightTrigger())
        )
      );
    onlyUp
      .and(leftTriggerPressed)
      .whileTrue(
        superMechanism.launcher.shooter.setSteppedSpeedFromAxis(() ->
          Value.of(-m_controller.getLeftTrigger())
        )
      );
    onlyUp
      .and(m_controller.rightBumper())
      .whileTrue(
        superMechanism.launcher.shooter.setVelocity(
          () -> ShooterConstants.Setpoints.MANUAL_VELOCITY
        )
      );
    onlyUp
      .and(noLetterButtons)
      .whileTrue(
        superMechanism.launcher.hood.setSpeedFromAxis(() -> Value.of(-m_controller.getRightY()))
      );
    onlyUp.and(m_controller.a()).onTrue(superMechanism.launcher.toggleAutoHome());
    onlyUp.and(m_controller.x()).onTrue(superMechanism.launcher.toggleIdle());

    // Intake
    onlyLeft
      .and(leftTriggerPressed)
      .whileTrue(
        superMechanism.intake.runner.setSpeedFromAxis(() ->
          Value.of(-m_controller.getLeftTrigger())
        )
      );
    onlyLeft
      .and(rightTriggerPressed)
      .whileTrue(
        superMechanism.intake.runner.setSpeedFromAxis(() ->
          Value.of(m_controller.getRightTrigger())
        )
      );
    onlyLeft
      .and(noLetterButtons)
      .whileTrue(
        superMechanism.intake.pivot.setSpeedFromAxis(() -> Value.of(-m_controller.getRightY()))
      );
    // Force the intake down in case the automatic deploy failed.
    onlyLeft.and(m_controller.a()).whileTrue(superMechanism.intake.deploy());
    onlyLeft
      .and(m_controller.y())
      .onTrue(superMechanism.intake.pivot.zeroEncoder());
    onlyLeft.and(m_controller.x()).whileTrue(superMechanism.intake.jiggle());

    // Floor and kicker
    onlyRight
      .and(rightTriggerPressed)
      .whileTrue(
        superMechanism.indexer.setFloorAndKickerSpeedFromAxis(() ->
          Value.of(m_controller.getRightTrigger())
        )
      );
    onlyRight
      .and(leftTriggerPressed)
      .whileTrue(
        superMechanism.indexer.setFloorAndKickerSpeedFromAxis(() ->
          Value.of(-m_controller.getLeftTrigger())
        )
      );
  }
}
