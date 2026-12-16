// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;

import first.robot.mechanisms.feeder.Feeder;
import first.robot.mechanisms.floor.Floor;
import first.robot.mechanisms.tunnel.Tunnel;

public class Robot extends OpModeRobot {
  public final Floor floor = new Floor();
  public final Feeder feeder = new Feeder();
  public final Tunnel tunnel = new Tunnel();

  public Robot() {}

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }
}
