// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.tunable.TunableDouble;

@Teleop(name = "Match")
public class MatchTeleop implements OpMode {

  private final Robot m_robot;
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public MatchTeleop(Robot robot)
  {
    m_robot = robot;
  }

  public void configureButtonBindings() {
    Trigger flywheelSpeed = new Trigger(enabled); // TODO: Replace with actual button binding for flywheel speed
  }

  @Override
  public void start() {
    TunableDouble[] flywheelTunables = m_robot.shooter.flywheel.initFlywheelTunables();
    enabled.ifTrue(m_robot.shooter.flywheel.keepRotationsPerSecond(flywheelTunables[0], flywheelTunables[1]));
  }
}