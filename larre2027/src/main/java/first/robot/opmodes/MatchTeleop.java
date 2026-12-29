// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import first.robot.Robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.XboxController;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.command3.button.CommandXboxController;


@Teleop(name = "Match")
public class MatchTeleop implements OpMode {
  private final Robot m_robot;
  private final CommandXboxController m_controller = new CommandXboxController(MatchTeleopConstants.DEFAULT_CONTROLLER_PORT);

  public MatchTeleop(Robot robot) {
    m_robot = robot;
    configureKeyBindings();
  }

  private void configureKeyBindings() {
    final Trigger flywheelSpeedUpTrigger = m_controller.rightBumper();
    final Trigger flywheelSpeedDownTrigger = m_controller.leftBumper();


    flywheelSpeedUpTrigger.ifTrue(m_robot.m_shooter.SetFlywheelThrottle(Math.max(m_robot.m_shooter.getFlywheelThrottle() - MatchTeleopConstants.FLYWHEEL_SPEED_INCREMENT, -1.0)));
    flywheelSpeedDownTrigger.ifTrue(m_robot.m_shooter.SetFlywheelThrottle(Math.min(m_robot.m_shooter.getFlywheelThrottle() + MatchTeleopConstants.FLYWHEEL_SPEED_INCREMENT, 0.0)));

    final Trigger intakeUpTrigger = m_controller.dpadUp();
    final Trigger intakeDownTrigger = m_controller.dpadDown();

    intakeUpTrigger.ifTrue(m_robot.m_intakePivot.intakeMove(true));
    intakeDownTrigger.ifTrue(m_robot.m_intakePivot.intakeMove(false));
  }
}