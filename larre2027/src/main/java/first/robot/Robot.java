// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.intake.intakePivot.IntakePivot;

public class Robot extends OpModeRobot {
  public final Shooter m_shooter = new Shooter();
  public final IntakePivot m_intakePivot = new IntakePivot();

  public Robot() {}

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }
}
