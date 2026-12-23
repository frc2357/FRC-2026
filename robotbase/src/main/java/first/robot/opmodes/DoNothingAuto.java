package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/** Placeholder so the match has an auto opmode until a v3 ChoreoLib exists (plan U7). */
@Autonomous(name = "Do Nothing")
public class DoNothingAuto extends PeriodicOpMode {

  private final Robot m_robot;

  public DoNothingAuto(Robot robot) {
    m_robot = robot;
    robot.superMechanism.launcher.setDefaultCommands();
  }

  @Override
  public void start() {
    m_robot.shiftTimer.start();
  }
}
