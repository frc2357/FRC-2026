// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import first.robot.Robot;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.XboxController;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.tunable.TunableDouble;

@Teleop(name = "Match")
public class MatchTeleop implements OpMode {

  private final Robot m_robot;
  private final Trigger enabled = new Trigger(RobotState::isEnabled);
  private final TunableDouble[] flywheelTunables;

  public MatchTeleop(Robot robot)
  {
    m_robot = robot;
    flywheelTunables = m_robot.shooter.flywheel.initFlywheelTunables();
  }
   
  public void configureButtonBindings() {
    XboxController controller = new XboxController(0);
    
    Trigger flywheelSpeedDownTrigger = new Trigger(() -> controller.getLeftTrigger() > 0.1);
    Trigger flywheelSpeedUpTrigger = new Trigger(() -> controller.getRightTrigger() > 0.1);

    flywheelSpeedDownTrigger.ifTrue(Command.noRequirements((coro) -> 
      flywheelTunables[0].set(flywheelTunables[0].get() - 0.1))
      .named("Decrease flywheel speed"));

    flywheelSpeedUpTrigger.ifTrue(Command.noRequirements((coro) ->
      flywheelTunables[0].set(flywheelTunables[0].get() + 0.1))
      .named("Increase flywheel speed"));
  }

  @Override
  public void start() {
    enabled.ifTrue(m_robot.shooter.flywheel.keepRotationsPerSecond(flywheelTunables[0], flywheelTunables[1]));
    flywheelTunables[1].set(1);
    configureButtonBindings();
  }
}