// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import first.robot.Robot;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.XboxController;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command3.button.CommandXboxController;


@Teleop(name = "Match")
public class MatchTeleop implements OpMode {
  private final Robot m_robot;
  private final XboxController m_controller = new XboxController(MatchTeleopConstants.DEFAULT_CONTROLLER_PORT);
  private final CommandXboxController m_CmdController = new CommandXboxController(m_controller);

  public MatchTeleop(Robot robot) {
    m_robot = robot;
    configureKeyBindings();
  }

  private void configureKeyBindings() {
    final Trigger panicFlywheelTrigger = m_CmdController.dpadRight();
    final Supplier getRightY = () -> m_controller.getRightY();

    panicFlywheelTrigger.retryWhileTrue(m_robot.m_shooter.setFlywheelThrottle(getRightY));
    panicFlywheelTrigger.onFalse(m_robot.m_shooter.setFlywheelThrottle(0));

    final Trigger intakeUpTrigger = m_CmdController.dpadUp();
    final Trigger intakeDownTrigger = m_CmdController.dpadDown();

    intakeUpTrigger.onTrue(m_robot.m_intake.intakeMove(true));
    intakeDownTrigger.onTrue(m_robot.m_intake.intakeMove(false));

  }
}