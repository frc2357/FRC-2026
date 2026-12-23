package first.robot.opmodes;

import first.robot.Robot;
import first.robot.controls.PitControls;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

@Utility(name = "Pit")
public class PitUtility extends PeriodicOpMode {

  public PitUtility(Robot robot) {
    new PitControls(robot);
    robot.superMechanism.launcher.setDefaultCommands();
  }
}
